#include "rtk/quality/reference_selector.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace rtk::quality {

ReferenceSelector::ReferenceSelector(ReferenceSelectorConfig config)
    : config_(config) {}

void ReferenceSelector::reset() {
  current_ref_ = std::nullopt;
  superior_candidate_ = std::nullopt;
  superior_epochs_count_ = 0;
}

std::optional<ReferenceDecision> ReferenceSelector::select(
    const QualityEpoch& base_quality,
    const QualityEpoch& rover_quality,
    const std::vector<models::StationSignalRow>& geometry_rows) {
  const auto profile = models::dual_profile(core::Constellation::GPS);
  if (!profile.has_value()) return std::nullopt;
  return select(base_quality, rover_quality, geometry_rows,
                models::DdGroupKey{core::Constellation::GPS, profile->first,
                                   profile->second, "gps_1c2w"});
}

std::optional<ReferenceDecision> ReferenceSelector::select(
    const QualityEpoch& base_quality,
    const QualityEpoch& rover_quality,
    const std::vector<models::StationSignalRow>& geometry_rows,
    const models::DdGroupKey& group) {
  // 1. 从当前双站几何行按卫星汇总两站高度角和两个频点的出现情况。
  // 同一卫星若有重复几何行，保留较高高度角；质量弧状态在后续单独核验。
  struct SatGeomInfo {
    std::optional<double> base_elev_rad;
    std::optional<double> rover_elev_rad;
    bool has_base_first = false;
    bool has_base_second = false;
    bool has_rover_first = false;
    bool has_rover_second = false;
    navigation::OrbitClass orbit = navigation::OrbitClass::Meo;
  };

  std::map<core::SatelliteId, SatGeomInfo> sat_geoms;

  for (const auto& row : geometry_rows) {
    if (row.measurement.satellite.constellation() != group.constellation ||
        (row.measurement.signal != group.first && row.measurement.signal != group.second)) {
      continue;
    }
    const auto sat = row.measurement.satellite;
    auto& info = sat_geoms[sat];
    info.orbit = row.geometry.orbit;
    const bool is_base = (row.station_id.role == decode::StationRole::Base);
    const bool is_rover = (row.station_id.role == decode::StationRole::Rover);
    const bool is_first = row.measurement.signal == group.first;
    const bool is_second = row.measurement.signal == group.second;

    if (is_base) {
      if (!info.base_elev_rad.has_value() || row.geometry.elevation_rad > *info.base_elev_rad) {
        info.base_elev_rad = row.geometry.elevation_rad;
      }
      if (is_first) info.has_base_first = true;
      if (is_second) info.has_base_second = true;
    } else if (is_rover) {
      if (!info.rover_elev_rad.has_value() || row.geometry.elevation_rad > *info.rover_elev_rad) {
        info.rover_elev_rad = row.geometry.elevation_rad;
      }
      if (is_first) info.has_rover_first = true;
      if (is_second) info.has_rover_second = true;
    }
  }

  // 2. 候选必须同时满足：两站均有完整双频、均高于截止角，且四条载波弧
  // 都处于可用状态。使用两站较小高度角作为共同评分，避免一站几何很差。
  struct Candidate {
    core::SatelliteId sat;
    double score_elev_rad = 0.0;
    bool is_geo = false;
  };

  std::vector<Candidate> qualified_candidates;

  for (const auto& [sat, info] : sat_geoms) {
    if (!info.base_elev_rad.has_value() || !info.rover_elev_rad.has_value() ||
        !info.has_base_first || !info.has_base_second ||
        !info.has_rover_first || !info.has_rover_second) {
      continue;
    }

    if (*info.base_elev_rad < config_.min_elevation_rad ||
        *info.rover_elev_rad < config_.min_elevation_rad) {
      continue;
    }

    // 检查双站两频质量：必须均有有效连续相位弧
    bool quality_pass = true;
    for (const auto& sig : {group.first, group.second}) {
      if (!base_quality.has_valid_phase(sat, sig) || !rover_quality.has_valid_phase(sat, sig)) {
        quality_pass = false;
        break;
      }
    }

    if (!quality_pass) {
      continue;
    }

    const double min_elev = std::min(*info.base_elev_rad, *info.rover_elev_rad);
    qualified_candidates.push_back({sat, min_elev,
        group.constellation == core::Constellation::BeiDou &&
        info.orbit == navigation::OrbitClass::Geo});
  }

  // 3. 对候选星进行确定性降序排序（共同仰角大优先，同分按 SatelliteId 升序）。
  std::sort(qualified_candidates.begin(), qualified_candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.is_geo != b.is_geo) return !a.is_geo;
              if (std::abs(a.score_elev_rad - b.score_elev_rad) > 1e-6) {
                return a.score_elev_rad > b.score_elev_rad;
              }
              return a.sat < b.sat;
            });

  // 4. 无合格候选星的情况
  if (qualified_candidates.empty()) {
    if (current_ref_.has_value()) {
      auto old_ref = current_ref_;
      current_ref_ = std::nullopt;
      superior_candidate_ = std::nullopt;
      superior_epochs_count_ = 0;
      return ReferenceDecision{ReferenceAction::ResetGroup, std::nullopt, old_ref,
                               "NoQualifiedSatellitesAvailable", 0.0, 0};
    }
    return std::nullopt;
  }

  const auto top_cand = qualified_candidates.front();

  // 5. 先处理当前参考星是否仍在候选集中；失效时立即切换，不使用滞回，
  // 因为继续沿用会使当前双差组失去可观测性。
  if (!current_ref_.has_value()) {
    // 首次确定基准星
    current_ref_ = top_cand.sat;
    superior_candidate_ = std::nullopt;
    superior_epochs_count_ = 0;
    return ReferenceDecision{ReferenceAction::Change, top_cand.sat, std::nullopt,
                             "InitialSelection", top_cand.score_elev_rad, 0};
  }

  // 检查原参考星是否仍然合格
  auto it_curr = std::find_if(qualified_candidates.begin(), qualified_candidates.end(),
                              [this](const Candidate& c) { return c.sat == *current_ref_; });

  if (it_curr == qualified_candidates.end()) {
    // 原参考星已不合格（失锁、周跳或落入截止角），必须立即无滞回切换
    auto old_ref = *current_ref_;
    current_ref_ = top_cand.sat;
    superior_candidate_ = std::nullopt;
    superior_epochs_count_ = 0;

    // 检查原参考星是否发生了周跳或重置
    bool had_cycle_slip = false;
    for (const auto& q : {&base_quality, &rover_quality}) {
      for (const auto& rec : q->records) {
        if (rec.satellite == old_ref &&
            (rec.signal == group.first || rec.signal == group.second) &&
            rec.status == ArcStatus::Terminated) {
          had_cycle_slip = true;
          break;
        }
      }
    }

    const auto action = had_cycle_slip ? ReferenceAction::ResetGroup : ReferenceAction::Change;
    return ReferenceDecision{action, top_cand.sat, old_ref,
                             had_cycle_slip ? "ReferenceSlipped" : "ReferenceInvalidated",
                             top_cand.score_elev_rad, 0};
  }

  // 原参考星依然合格
  const double current_elev = it_curr->score_elev_rad;

  if (it_curr->is_geo && !top_cand.is_geo) {
    const auto old_ref = *current_ref_;
    current_ref_ = top_cand.sat;
    superior_candidate_ = std::nullopt;
    superior_epochs_count_ = 0;
    return ReferenceDecision{ReferenceAction::Change, top_cand.sat, old_ref,
                             "NonGeoPreferred", top_cand.score_elev_rad, 0};
  }

  if (top_cand.sat == *current_ref_) {
    // 原参考星仍是第一名
    superior_candidate_ = std::nullopt;
    superior_epochs_count_ = 0;
    return ReferenceDecision{ReferenceAction::Keep, *current_ref_, *current_ref_,
                             "CurrentOptimal", current_elev, 0};
  }

  // 出现比原参考星更高的候选星，只有高出滞回门限才累计连续优势历元。
  const double delta_elev = top_cand.score_elev_rad - current_elev;

  if (delta_elev >= config_.hysteresis_elevation_rad) {
    if (superior_candidate_ == top_cand.sat) {
      superior_epochs_count_++;
    } else {
      superior_candidate_ = top_cand.sat;
      superior_epochs_count_ = 1;
    }

    if (superior_epochs_count_ >= config_.hysteresis_epochs) {
      // 满足连续 N 历元且高出 5°，触发滞回切换
      auto old_ref = *current_ref_;
      current_ref_ = top_cand.sat;
      superior_candidate_ = std::nullopt;
      superior_epochs_count_ = 0;
      return ReferenceDecision{ReferenceAction::Change, top_cand.sat, old_ref,
                               "HysteresisPromoted", top_cand.score_elev_rad, 0};
    }

    // 处于连续占优的等待阶段
    return ReferenceDecision{
        ReferenceAction::Keep, *current_ref_, *current_ref_, "HysteresisWaiting",
        current_elev, static_cast<std::uint32_t>(superior_epochs_count_)};
  }

  // 虽然有更高星，但未达到门限；清除旧计数，避免把不连续的优势拼接起来。
  superior_candidate_ = std::nullopt;
  superior_epochs_count_ = 0;
  return ReferenceDecision{ReferenceAction::Keep, *current_ref_, *current_ref_,
                           "WithinHysteresisMargin", current_elev, 0};
}

GroupedReferenceSelector::GroupedReferenceSelector(ReferenceSelectorConfig config)
    : config_(config) {}

GroupReferenceDecisions GroupedReferenceSelector::select(
    const QualityEpoch& base_quality,
    const QualityEpoch& rover_quality,
    const std::vector<models::StationSignalRow>& geometry_rows) {
  std::set<models::DdGroupKey> groups;
  for (const auto& row : geometry_rows) {
    const auto profile = models::dual_profile(row.measurement.satellite.constellation());
    if (!profile.has_value()) continue;
    if (row.measurement.signal != profile->first && row.measurement.signal != profile->second) {
      continue;
    }
    groups.insert(models::DdGroupKey{profile->constellation, profile->first,
                                     profile->second, profile->group_bias_class});
  }
  for (const auto& [group, _] : selectors_) groups.insert(group);

  GroupReferenceDecisions decisions;
  for (const auto& group : groups) {
    auto [it, inserted] = selectors_.try_emplace(group, config_);
    (void)inserted;
    auto decision = it->second.select(base_quality, rover_quality, geometry_rows, group);
    if (decision.has_value()) decisions.emplace(group, std::move(*decision));
  }
  return decisions;
}

void GroupedReferenceSelector::reset() {
  selectors_.clear();
}

models::GroupReferences GroupedReferenceSelector::current_references() const {
  models::GroupReferences references;
  for (const auto& [group, selector] : selectors_) {
    if (const auto current = selector.current_reference(); current.has_value()) {
      references.emplace(group, *current);
    }
  }
  return references;
}

}  // namespace rtk::quality
