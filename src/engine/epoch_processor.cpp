#include "rtk/engine/epoch_processor.hpp"
#include "rtk/core/time_system.hpp"
#include "rtk/estimation/code_differential.hpp"
#include "rtk/estimation/float_wls.hpp"
#include "rtk/estimation/spp.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/models/signal_profile.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>

namespace rtk::engine {

namespace {

std::string satellite_identity(const core::SatelliteId& satellite) {
  std::ostringstream out;
  out << core::constellation_code(satellite.constellation()) << std::setfill('0')
      << std::setw(2) << satellite.prn();
  return out.str();
}

std::string identity_component(const std::string& value) {
  std::string escaped;
  escaped.reserve(value.size());
  for (const unsigned char ch : value) {
    if (ch == '%' || ch == ':' || ch == ';' || ch == '|') {
      constexpr char hex[] = "0123456789ABCDEF";
      escaped.push_back('%');
      escaped.push_back(hex[ch >> 4]);
      escaped.push_back(hex[ch & 0x0F]);
    } else {
      escaped.push_back(static_cast<char>(ch));
    }
  }
  return escaped;
}

std::string arc_identity(const decode::ArcId& arc) {
  std::ostringstream out;
  out << static_cast<int>(arc.station.role) << ':' << identity_component(arc.station.source) << ':'
      << satellite_identity(arc.satellite) << ':'
      << static_cast<unsigned>(arc.signal.band()) << ':'
      << static_cast<unsigned>(arc.signal.tracking_code()) << ':' << arc.number;
  return out.str();
}

std::string ambiguity_identity(const estimation::AmbiguityKey& ambiguity) {
  std::ostringstream out;
  // 保留 PRN/reference/bias 兼容键作为前缀；后缀再补足星座、信号和四条弧身份。
  out << ambiguity.target.prn() << ':' << ambiguity.reference.prn() << ':'
      << ambiguity.bias_class << "|constellation="
      << core::constellation_code(ambiguity.signal.constellation())
      << "|signal=" << static_cast<unsigned>(ambiguity.signal.band()) << '-'
      << static_cast<unsigned>(ambiguity.signal.tracking_code()) << "|target="
      << satellite_identity(ambiguity.target) << "|reference="
      << satellite_identity(ambiguity.reference) << "|tb="
      << arc_identity(ambiguity.target_base) << "|tr="
      << arc_identity(ambiguity.target_rover) << "|rb="
      << arc_identity(ambiguity.reference_base) << "|rr="
      << arc_identity(ambiguity.reference_rover);
  return out.str();
}

std::string precise_number(double value) {
  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10) << value;
  return out.str();
}

std::vector<models::DdGroupKey> required_multignss_groups(const SolveConfig& config) {
  std::vector<models::DdGroupKey> groups;
  const std::string pair_class = config.effective_receiver_pair_class();
  using System = core::Constellation;
  for (const auto constellation : models::kSupportedConstellations) {
    if (!config.supports_constellation(constellation)) continue;
    const auto profile = models::dual_profile(constellation);
    if (!profile.has_value()) continue;
    const auto comp_key = models::compatible_group(*profile, pair_class, profile->broadcast_bias_class);
    if (comp_key.has_value()) {
      groups.push_back(*comp_key);
    } else {
      groups.push_back(models::DdGroupKey{
          constellation, profile->first, profile->second,
          constellation == System::GPS ? "incompatible_gps" :
          constellation == System::BeiDou ? "incompatible_bds" : "incompatible_galileo"});
    }
  }
  return groups;
}

nlohmann::json shadow_record(const ambiguity::FixDiagnostics& diag,
                             const estimation::StateLayout& layout,
                             std::uint64_t budget) {
  std::uint64_t legacy_nodes = 0;
  for (const auto& item : diag.candidates) legacy_nodes += item.nodes;
  auto trials = nlohmann::json::array();
  for (const auto& item : diag.shadow) {
    std::vector<std::string> keys, identities;
    for (const auto& key : item.groups) {
      keys.push_back(std::string(1, core::constellation_code(key.constellation)) + ":" + key.bias_class);
    }
    for (const auto col : item.columns) {
      const auto index = static_cast<std::size_t>(col - layout.num_pos_states());
      identities.push_back(ambiguity_identity(layout.ambiguities.at(index)));
    }
    nlohmann::json row{{"groups", keys}, {"columns", item.columns}, {"identities", identities},
        {"stage", item.stage}, {"reason", item.reason}, {"nodes", item.nodes},
        {"remaining", item.remaining}, {"integers", item.integers}};
    if (item.ratio) row["ratio"] = *item.ratio;
    if (item.position && item.position_covariance) {
      const auto& x = *item.position;
      const auto& q = *item.position_covariance;
      row["position_ecef_m"] = {x.x(), x.y(), x.z()};
      row["covariance_m2"] = {{q(0,0), q(0,1), q(0,2)}, {q(1,0), q(1,1), q(1,2)},
                               {q(2,0), q(2,1), q(2,2)}};
    }
    trials.push_back(std::move(row));
  }
  const auto decision = [](const ambiguity::SelectionResult& value) {
    nlohmann::json out{{"reason", value.reason}, {"cross_checked", value.cross_checked},
                       {"max_separation_m", value.max_separation_m}, {"index", nullptr}};
    if (value.index) out["index"] = *value.index;
    return out;
  };
  nlohmann::json record{{"legacy_nodes", legacy_nodes}, {"budget", budget},
          {"shadow_reused", diag.shadow_reused},
          {"shadow_nodes", diag.shadow.empty() ? 0 : budget - diag.shadow.back().remaining},
          {"trace", decision(diag.trace_selection)},
          {"consistent", decision(diag.consistent_selection)}};
  if (diag.prediction) {
    const auto& x = *diag.prediction;
    record["prediction_ecef_m"] = {x.x(), x.y(), x.z()};
  }
  if (diag.startup_prediction_covariance_m2) {
    const auto& q = *diag.startup_prediction_covariance_m2;
    record["startup_prediction_covariance_m2"] = {
        {q(0,0), q(0,1), q(0,2)}, {q(1,0), q(1,1), q(1,2)}, {q(2,0), q(2,1), q(2,2)}};
  }
  record["candidates"] = std::move(trials);
  return record;
}

void copy_group_fix_diagnostics(estimation::Solution& solution,
                                const ambiguity::FixDiagnostics& diagnostics) {
  solution.group_diagnostics.clear();
  for (const auto& group : diagnostics.groups) {
    estimation::GroupSolutionDiagnostics output;
    output.group =
        std::string(1, core::constellation_code(group.key.constellation)) + ":" +
        group.key.bias_class;
    output.reference = group.reference;
    output.satellite_count = static_cast<int>(group.satellites);
    output.integer_dimension = static_cast<int>(group.integer_dimension);
    output.exclusion_reason = group.exclusion_reason;
    solution.group_diagnostics.push_back(std::move(output));
  }
}

void copy_candidate_fix_diagnostics(
    estimation::Solution& solution, const ambiguity::FixDiagnostics& diagnostics) {
  solution.candidate_diagnostics.clear();
  for (std::size_t i = 0; i < diagnostics.candidates.size(); ++i) {
    if (i != 0) solution.candidate_diagnostics += ";";
    const auto& candidate = diagnostics.candidates[i];
    solution.candidate_diagnostics += candidate.name + ":" +
                                      (candidate.accepted ? "accepted" : "rejected") + ":" +
                                      candidate.reason + ":dim=" +
                                      std::to_string(candidate.dimension) + ":nodes=" +
                                      std::to_string(candidate.nodes);
    if (candidate.ratio.has_value()) {
      solution.candidate_diagnostics += ":ratio=" + precise_number(*candidate.ratio);
    }
    if (candidate.velocity_delta_m_s.has_value()) {
      const auto& v = *candidate.velocity_delta_m_s;
      solution.candidate_diagnostics += ":dv_m_s=" + precise_number(v.x()) + "," +
          precise_number(v.y()) + "," + precise_number(v.z());
    }
    if (candidate.velocity_cov_eigenvalues_m2_s2.has_value()) {
      const auto& e = *candidate.velocity_cov_eigenvalues_m2_s2;
      solution.candidate_diagnostics += ":eig_v_m2_s2=" + precise_number(e.x()) + "," +
          precise_number(e.y()) + "," + precise_number(e.z());
    }
    if (candidate.velocity_cov_condition.has_value()) {
      solution.candidate_diagnostics += ":cond_v=" +
          precise_number(*candidate.velocity_cov_condition);
    }
    if (candidate.velocity_mahalanobis2.has_value()) {
      solution.candidate_diagnostics += ":maha_v2=" +
          precise_number(*candidate.velocity_mahalanobis2);
    }
    if (candidate.fixed_residual_weighted_sse.has_value()) {
      solution.candidate_diagnostics += ":fixed_residual_weighted_sse=" +
          precise_number(*candidate.fixed_residual_weighted_sse);
    }
    if (candidate.fixed_residual_rows.has_value()) {
      solution.candidate_diagnostics += ":fixed_residual_rows=" +
          std::to_string(*candidate.fixed_residual_rows);
    }
  }
}

}  // namespace

void detail::copy_conditioned_ambiguity_output(
    estimation::Solution& solution,
    const estimation::StateLayout& layout,
    const ambiguity::ConditionalFix& fixed) {
  solution.fixed_integers.clear();
  solution.fixed_ambiguity_identities.clear();
  for (const int col : fixed.conditioned_columns) {
    const int amb_index = col - layout.num_pos_states();
    if (amb_index < 0 || amb_index >= static_cast<int>(layout.ambiguities.size()) ||
        col < 0 || col >= fixed.x.size()) {
      continue;
    }
    solution.fixed_integers.push_back(
        static_cast<std::int64_t>(std::round(fixed.x(col))));
    solution.fixed_ambiguity_identities.push_back(
        ambiguity_identity(layout.ambiguities[static_cast<std::size_t>(amb_index)]));
  }
}

EpochProcessor::EpochProcessor(const SolveConfig& config, const navigation::NavigationStore& store)
    : config_(config),
      store_(store),
      base_tracker_([&]() {
        quality::ArcTrackerConfig cfg;
        if (config.sample_interval_s > 0.0) {
          cfg.sample_interval_s = config.sample_interval_s;
        }
        cfg.phase_noise_a_m = config.model.phase_a_m;
        cfg.phase_noise_b_m = config.model.phase_b_m;
        cfg.code_noise_a_m = config.model.code_a_m;
        cfg.code_noise_b_m = config.model.code_b_m;
        return quality::ArcTracker(cfg);
      }()),
      rover_tracker_([&]() {
        quality::ArcTrackerConfig cfg;
        if (config.sample_interval_s > 0.0) {
          cfg.sample_interval_s = config.sample_interval_s;
        }
        cfg.phase_noise_a_m = config.model.phase_a_m;
        cfg.phase_noise_b_m = config.model.phase_b_m;
        cfg.code_noise_a_m = config.model.code_a_m;
        cfg.code_noise_b_m = config.model.code_b_m;
        return quality::ArcTracker(cfg);
      }()) {
  if (config_.estimator == EstimatorType::GpsFloatEkf) {
    float_filter_.emplace(config_);
  }
  if (config_.base_station.has_value() &&
      config_.base_station->arp_ecef_m.allFinite() &&
      config_.base_station->arp_ecef_m.norm() > 1000.0) {
    base_running_seed_ = config_.base_station->arp_ecef_m;
  }
}

void EpochProcessor::set_base_seed(const core::Ecef& seed) noexcept {
  if (seed.allFinite() && seed.norm() > 1000.0) {
    base_running_seed_ = seed;
  }
}

void EpochProcessor::set_rover_seed(const core::Ecef& seed) noexcept {
  if (seed.allFinite() && seed.norm() > 1000.0) {
    rover_running_seed_ = seed;
  }
}

std::optional<core::Ecef> EpochProcessor::base_running_seed() const noexcept {
  return base_running_seed_;
}

std::optional<core::Ecef> EpochProcessor::rover_running_seed() const noexcept {
  return rover_running_seed_;
}

void EpochProcessor::reset() {
  if (float_filter_.has_value()) {
    float_filter_.emplace(config_);
  }
  quality::ArcTrackerConfig cfg;
  if (config_.sample_interval_s > 0.0) {
    cfg.sample_interval_s = config_.sample_interval_s;
  }
  cfg.phase_noise_a_m = config_.model.phase_a_m;
  cfg.phase_noise_b_m = config_.model.phase_b_m;
  cfg.code_noise_a_m = config_.model.code_a_m;
  cfg.code_noise_b_m = config_.model.code_b_m;
  base_tracker_ = quality::ArcTracker(cfg);
  rover_tracker_ = quality::ArcTracker(cfg);
}

PreparedEpoch EpochProcessor::prepare(const sync::EpochPair& pair) {
  // 准备阶段先分别对两站执行 SPP，再以卫星/信号交集建立双站快照。
  // 站端几何和质量评估只来自各自 raw_epoch，避免把一站的成功状态传播到另一站。
  PreparedEpoch prepared;
  prepared.pair = pair;
  prepared.rover_minus_base_ns = pair.rover_minus_base_ns;
  prepared.waited_ns = pair.waited_ns;

  // 统一站端观测质量入口：每条站端观测仅观察一次且必定观察一次 (R05)
  prepared.base_quality = base_tracker_.observe(*pair.base);
  prepared.rover_quality = rover_tracker_.observe(*pair.rover);

  // 1. 基准站独立 SPP 求解
  auto base_res = estimation::solve_spp_detailed(*pair.base, store_, config_, base_running_seed_);
  if (base_res.solution.status == estimation::SolutionStatus::Spp &&
      base_res.solution.position_ecef_m.has_value()) {
    base_running_seed_ = base_res.solution.position_ecef_m;
  }
  StationPreparation base_prep;
  base_prep.station_id = pair.base->station;
  base_prep.time = pair.base->time;
  base_prep.raw_epoch = pair.base;
  base_prep.spp_solution = std::move(base_res.solution);
  base_prep.geometries = std::move(base_res.geometries);
  base_prep.quality_assessments = std::move(base_res.quality_assessments);
  base_prep.used_satellites = std::move(base_res.used_satellites);
  base_prep.rejected_satellites = std::move(base_res.rejected_satellites);
  base_prep.rejection_reasons = std::move(base_res.rejection_reasons);
  base_prep.spp_satellite_audit = std::move(base_res.satellite_audit);

  // 2. 流动站独立 SPP 求解
  auto rover_res = estimation::solve_spp_detailed(*pair.rover, store_, config_, rover_running_seed_);
  if (rover_res.solution.status == estimation::SolutionStatus::Spp &&
      rover_res.solution.position_ecef_m.has_value()) {
    rover_running_seed_ = rover_res.solution.position_ecef_m;
  }
  StationPreparation rover_prep;
  rover_prep.station_id = pair.rover->station;
  rover_prep.time = pair.rover->time;
  rover_prep.raw_epoch = pair.rover;
  rover_prep.spp_solution = std::move(rover_res.solution);
  rover_prep.geometries = std::move(rover_res.geometries);
  rover_prep.quality_assessments = std::move(rover_res.quality_assessments);
  rover_prep.used_satellites = std::move(rover_res.used_satellites);
  rover_prep.rejected_satellites = std::move(rover_res.rejected_satellites);
  rover_prep.rejection_reasons = std::move(rover_res.rejection_reasons);
  rover_prep.spp_satellite_audit = std::move(rover_res.satellite_audit);

  // 3. 提取共视星与信号频点：交集是后续差分观测的候选集合，不等于最终可解集合。
  std::set<core::SatelliteId> base_sats;
  std::set<core::SignalId> base_signals;
  std::map<core::SatelliteId, std::map<core::SignalId, const decode::SignalMeasurement*>> base_meas;
  for (const auto& sig : pair.base->signals) {
    base_sats.insert(sig.satellite);
    base_signals.insert(sig.signal);
    base_meas[sig.satellite][sig.signal] = &sig;
  }

  std::set<core::SatelliteId> rover_sats;
  std::set<core::SignalId> rover_signals;
  std::map<core::SatelliteId, std::map<core::SignalId, const decode::SignalMeasurement*>> rover_meas;
  for (const auto& sig : pair.rover->signals) {
    rover_sats.insert(sig.satellite);
    rover_signals.insert(sig.signal);
    rover_meas[sig.satellite][sig.signal] = &sig;
  }

  for (const auto& s : base_sats) {
    if (rover_sats.count(s)) {
      prepared.common_satellites.push_back(s);
    }
  }
  for (const auto& sig : base_signals) {
    if (rover_signals.count(sig)) {
      prepared.common_signals.push_back(sig);
    }
  }
  for (const auto& sat : prepared.common_satellites) {
    const auto& b_map = base_meas[sat];
    const auto& r_map = rover_meas[sat];
    std::vector<core::SignalId> sigs;
    for (const auto& [sig_id, _] : b_map) {
      if (r_map.find(sig_id) != r_map.end()) {
        sigs.push_back(sig_id);
      }
    }
    prepared.common_satellite_signals[sat] = std::move(sigs);
  }

  // 4. 双频码可用与双频载波可用集合判断 (R02)。每个候选同时检查两站几何、伪距范围、
  // 质量评估、载波锁定、半周标志和对应星历，缺一项都不能进入载波差分集合。
  for (const auto& sat : prepared.common_satellites) {
    const auto prof = models::dual_profile(sat.constellation());
    if (!prof.has_value()) continue;

    const auto& b_map = base_meas[sat];
    const auto& r_map = rover_meas[sat];

    auto b_it1 = b_map.find(prof->first);
    auto b_it2 = b_map.find(prof->second);
    auto r_it1 = r_map.find(prof->first);
    auto r_it2 = r_map.find(prof->second);

    const bool has_dual_b = (b_it1 != b_map.end() && b_it2 != b_map.end());
    const bool has_dual_r = (r_it1 != r_map.end() && r_it2 != r_map.end());

    if (has_dual_b && has_dual_r) {
      // 必须在双站均成功计算出有效站端几何
      auto b_geom_it = base_prep.geometries.find(sat);
      auto r_geom_it = rover_prep.geometries.find(sat);
      const bool has_geom_b = (b_geom_it != base_prep.geometries.end());
      const bool has_geom_r = (r_geom_it != rover_prep.geometries.end());

      // 伪距合法性检查：有限、正值且在物理合理上限内 (0 < pr < 1e8)
      const auto is_valid_pr = [](const std::optional<double>& pr) {
        return pr.has_value() && std::isfinite(*pr) && *pr > 0.0 && *pr < 1e8;
      };

      const bool b_code_ok = is_valid_pr(b_it1->second->pseudorange_m) &&
                             is_valid_pr(b_it2->second->pseudorange_m);
      const bool r_code_ok = is_valid_pr(r_it1->second->pseudorange_m) &&
                             is_valid_pr(r_it2->second->pseudorange_m);

      // 质量评估必须明确存在且通过，严禁因缺项默认放行
      auto b_q_it = base_prep.quality_assessments.find(sat);
      auto r_q_it = rover_prep.quality_assessments.find(sat);
      const bool b_qual_ok = (b_q_it != base_prep.quality_assessments.end() && b_q_it->second.passed);
      const bool r_qual_ok = (r_q_it != rover_prep.quality_assessments.end() && r_q_it->second.passed);

      const bool code_avail = has_geom_b && has_geom_r && b_code_ok && r_code_ok && b_qual_ok && r_qual_ok;
      if (code_avail) {
        prepared.code_available_satellites.push_back(sat);
      }

      // 载波可用性：
      // 1. 必须具备双频码可用性（含几何与质量达标）；
      // 2. 两站均具备有效有限的 phase_cycles（严禁使用 raw_phase_cycles 代替有效 phase）；
      // 3. 必须处于锁定状态，无半周模糊（half_cycle_ambiguous == false，且 phase_locked/code_locked 不为 false）；
      // 4. 双站具备有效星历。
      const auto is_valid_phase = [](const decode::SignalMeasurement& m) {
        if (!m.phase_cycles.has_value() || !std::isfinite(*m.phase_cycles)) {
          return false;
        }
        if (m.half_cycle_ambiguous.value_or(false)) {
          return false;
        }
        if (m.loss_of_lock.value_or(false)) {
          return false;
        }
        if (m.tracking.phase_locked.has_value() && !*m.tracking.phase_locked) {
          return false;
        }
        if (m.tracking.code_locked.has_value() && !*m.tracking.code_locked) {
          return false;
        }
        return true;
      };

      const bool b_carr_ok = is_valid_phase(*b_it1->second) && is_valid_phase(*b_it2->second);
      const bool r_carr_ok = is_valid_phase(*r_it1->second) && is_valid_phase(*r_it2->second);

      const bool has_eph_b = (has_geom_b && !b_geom_it->second.ephemeris_id.empty());
      const bool has_eph_r = (has_geom_r && !r_geom_it->second.ephemeris_id.empty());

      if (code_avail && b_carr_ok && r_carr_ok && has_eph_b && has_eph_r) {
        prepared.carrier_available_satellites.push_back(sat);
      }
    }

    // 记录星历版本 ID
    auto geom_it = rover_prep.geometries.find(sat);
    if (geom_it != rover_prep.geometries.end() && !geom_it->second.ephemeris_id.empty()) {
      prepared.ephemeris_ids[sat] = geom_it->second.ephemeris_id;
    } else {
      auto b_geom_it = base_prep.geometries.find(sat);
      if (b_geom_it != base_prep.geometries.end() && !b_geom_it->second.ephemeris_id.empty()) {
        prepared.ephemeris_ids[sat] = b_geom_it->second.ephemeris_id;
      }
    }
  }

  // 5. 准备状态判定
  const bool base_ok = (base_prep.spp_solution.status == estimation::SolutionStatus::Spp);
  const bool rover_ok = (rover_prep.spp_solution.status == estimation::SolutionStatus::Spp);

  if (base_ok && rover_ok) {
    prepared.status = PreparationStatus::Complete;
  } else if (!base_ok && rover_ok) {
    prepared.status = PreparationStatus::PartialBaseFailed;
    for (auto r : base_prep.spp_solution.reasons) {
      if (std::find(prepared.reasons.begin(), prepared.reasons.end(), r) == prepared.reasons.end()) {
        prepared.reasons.push_back(r);
      }
    }
  } else if (base_ok && !rover_ok) {
    prepared.status = PreparationStatus::PartialRoverFailed;
    for (auto r : rover_prep.spp_solution.reasons) {
      if (std::find(prepared.reasons.begin(), prepared.reasons.end(), r) == prepared.reasons.end()) {
        prepared.reasons.push_back(r);
      }
    }
  } else {
    prepared.status = PreparationStatus::BothFailed;
    for (auto r : base_prep.spp_solution.reasons) {
      if (std::find(prepared.reasons.begin(), prepared.reasons.end(), r) == prepared.reasons.end()) {
        prepared.reasons.push_back(r);
      }
    }
    for (auto r : rover_prep.spp_solution.reasons) {
      if (std::find(prepared.reasons.begin(), prepared.reasons.end(), r) == prepared.reasons.end()) {
        prepared.reasons.push_back(r);
      }
    }
  }

  prepared.base = std::move(base_prep);
  prepared.rover = std::move(rover_prep);
  return prepared;
}

estimation::Solution EpochProcessor::solve_prepared(const PreparedEpoch& prepared) {
  // 依据 estimator 分派后续估计器；此函数只消费已冻结的 PreparedEpoch，
  // 因而不会重新读取输入流或改变配对结果。
  const auto& pair = prepared.pair;
  const auto& spp = prepared.rover.spp_solution;

  if (config_.estimator == EstimatorType::SppIf ||
      config_.estimator == EstimatorType::SppSingle) {
    return spp;
  }

  if (config_.estimator == EstimatorType::CodeDd) {
    // 基站已知 ARP 坐标优先，确保基站 SPP 诊断失败不阻塞已知基站 RTK
    core::Ecef dd_seed = spp.position_ecef_m.value_or(
        rover_running_seed_.value_or(core::Ecef::Zero()));
    estimation::Solution dd = estimation::solve_code_differential(pair, store_, config_, dd_seed);
    if (dd.status == estimation::SolutionStatus::Dgnss) {
      if (dd.position_ecef_m.has_value()) {
        rover_running_seed_ = dd.position_ecef_m;
      }
      return dd;
    }

    // DGNSS 失败降级为流动站 SPP，附原 DGNSS 失败原因
    if (spp.status == estimation::SolutionStatus::Spp) {
      estimation::Solution degraded = spp;
      for (auto r : dd.reasons) {
        if (std::find(degraded.reasons.begin(), degraded.reasons.end(), r) == degraded.reasons.end()) {
          degraded.reasons.push_back(r);
        }
      }
      return degraded;
    }

    estimation::Solution inv;
    inv.time = pair.rover->time;
    inv.status = estimation::SolutionStatus::Invalid;
    inv.estimator = std::string(to_string(config_.estimator));
    inv.navigation_policy = std::string(to_string(config_.navigation_policy));
    inv.reasons = dd.reasons;
    for (auto r : spp.reasons) {
      if (std::find(inv.reasons.begin(), inv.reasons.end(), r) == inv.reasons.end()) {
        inv.reasons.push_back(r);
      }
    }
    return inv;
  }

  if (config_.estimator == EstimatorType::GpsFloatWls) {
    core::Ecef wls_seed = spp.position_ecef_m.value_or(
        rover_running_seed_.value_or(core::Ecef::Zero()));

    quality::QualityEpoch base_q = prepared.base_quality.has_value()
                                       ? *prepared.base_quality
                                       : base_tracker_.observe(*pair.base);
    quality::QualityEpoch rover_q = prepared.rover_quality.has_value()
                                        ? *prepared.rover_quality
                                        : rover_tracker_.observe(*pair.rover);

    estimation::FloatWlsResult wls_res = (config_.uses_grouped_solver() ||
                                          config_.residual_atmosphere == "iono_estimated")
        ? estimation::solve_grouped_float_wls(pair, store_, config_, wls_seed, {}, &base_q, &rover_q)
        : estimation::solve_float_wls(pair, store_, config_, wls_seed, std::nullopt, &base_q, &rover_q);

    if (wls_res.state.has_value()) {
      last_float_state_for_audit_ = wls_res.state;
      last_geometry_rows_for_audit_ = wls_res.geometry_rows;
    }

    if (wls_res.solution.status == estimation::SolutionStatus::Float) {
      if (config_.ambiguity.enabled && wls_res.state.has_value()) {
        const core::Ecef base_pos = config_.base_station->arp_ecef_m;

        ambiguity::FixOptions fix_opts = config_.ambiguity.options;
        fix_opts.receiver_pair_class = config_.effective_receiver_pair_class();

        ambiguity::FixAttempt attempt = (config_.uses_grouped_solver() ||
                                         config_.residual_atmosphere == "iono_estimated")
            ? ambiguity::attempt_grouped_fix(
                  *wls_res.state, wls_res.solution, wls_res.geometry_rows, base_pos,
                  rover_q, base_q, config_.model, required_multignss_groups(config_),
                  fix_opts)
            : ambiguity::attempt_gps_fix(
                  *wls_res.state, wls_res.solution, wls_res.geometry_rows, base_pos,
                  rover_q, base_q, config_.model, fix_opts);

        if (fix_opts.subset_mode == ambiguity::SubsetMode::Shadow)
          shadow_ = shadow_record(attempt.diagnostics, wls_res.state->layout, fix_opts.max_search_nodes);
        wls_res.solution.s1 = attempt.diagnostics.s1;
        wls_res.solution.s2 = attempt.diagnostics.s2;
        wls_res.solution.ratio = attempt.diagnostics.ratio;
        wls_res.solution.fix_reason = attempt.diagnostics.reason;
        wls_res.solution.ambiguity_dimension = static_cast<int>(attempt.diagnostics.dimension);
        wls_res.solution.search_nodes_budget = config_.ambiguity.options.max_search_nodes;
        wls_res.solution.search_nodes_visited = attempt.diagnostics.nodes;
        copy_group_fix_diagnostics(wls_res.solution, attempt.diagnostics);
        copy_candidate_fix_diagnostics(wls_res.solution, attempt.diagnostics);
        if (config_.base_station && config_.base_station->info.sigma_ecef_m) {
          const auto& s = *config_.base_station->info.sigma_ecef_m;
          Eigen::Matrix3d b_cov = Eigen::Matrix3d::Zero();
          b_cov(0, 0) = s[0] * s[0];
          b_cov(1, 1) = s[1] * s[1];
          b_cov(2, 2) = s[2] * s[2];
          wls_res.solution.base_uncertainty_m2 = b_cov;
        }
        for (const auto& amb : wls_res.state->layout.ambiguities) {
          wls_res.solution.ambiguity_identities.push_back(ambiguity_identity(amb));
        }

        if (attempt.diagnostics.accepted && attempt.fixed.has_value()) {
          estimation::Solution fixed_sol = wls_res.solution;
          fixed_sol.status = estimation::SolutionStatus::Fixed;
          fixed_sol.position_ecef_m = attempt.fixed->x.head<3>();
          fixed_sol.position_covariance_m2 = attempt.fixed->covariance.topLeftCorner<3, 3>();
          fixed_sol.covariance_condition_note = "conditional_on_integers_and_base";
          if (!attempt.diagnostics.candidates.empty()) {
            const auto& accepted = attempt.diagnostics.candidates.back();
            fixed_sol.fixed_residual_weighted_sse = accepted.fixed_residual_weighted_sse;
            if (accepted.fixed_residual_rows) {
              fixed_sol.fixed_residual_rows = static_cast<int>(*accepted.fixed_residual_rows);
            }
          }
          detail::copy_conditioned_ambiguity_output(
              fixed_sol, wls_res.state->layout, *attempt.fixed);
          if (fixed_sol.position_ecef_m.has_value()) {
            rover_running_seed_ = fixed_sol.position_ecef_m;
          }
          return fixed_sol;
        }

        if (wls_res.solution.position_ecef_m.has_value()) {
          rover_running_seed_ = wls_res.solution.position_ecef_m;
        }
        return wls_res.solution;
      }

      if (wls_res.solution.position_ecef_m.has_value()) {
        rover_running_seed_ = wls_res.solution.position_ecef_m;
      }
      return wls_res.solution;
    }

    if (spp.status == estimation::SolutionStatus::Spp) {
      estimation::Solution degraded = spp;
      for (auto r : wls_res.solution.reasons) {
        if (std::find(degraded.reasons.begin(), degraded.reasons.end(), r) == degraded.reasons.end()) {
          degraded.reasons.push_back(r);
        }
      }
      return degraded;
    }

    estimation::Solution inv;
    inv.time = pair.rover->time;
    inv.status = estimation::SolutionStatus::Invalid;
    inv.estimator = std::string(to_string(config_.estimator));
    inv.navigation_policy = std::string(to_string(config_.navigation_policy));
    inv.reasons = wls_res.solution.reasons;
    for (auto r : spp.reasons) {
      if (std::find(inv.reasons.begin(), inv.reasons.end(), r) == inv.reasons.end()) {
        inv.reasons.push_back(r);
      }
    }
    return inv;
  }

  if (config_.estimator == EstimatorType::GpsFloatEkf) {
    if (!float_filter_.has_value()) {
      float_filter_.emplace(config_);
    }
    core::Ecef ekf_seed = spp.position_ecef_m.value_or(
        rover_running_seed_.value_or(core::Ecef::Zero()));
    quality::QualityEpoch base_q = prepared.base_quality.has_value()
                                       ? *prepared.base_quality
                                       : base_tracker_.observe(*pair.base);
    quality::QualityEpoch rover_q = prepared.rover_quality.has_value()
                                        ? *prepared.rover_quality
                                        : rover_tracker_.observe(*pair.rover);

    estimation::Solution ekf_sol = float_filter_->process(
        pair, store_, base_q, rover_q, std::nullopt, ekf_seed);
    if (ekf_sol.status == estimation::SolutionStatus::Float) {
      last_float_state_for_audit_ = float_filter_->snapshot();
      last_geometry_rows_for_audit_ = float_filter_->last_geometry_rows();
    }

    if (ekf_sol.status == estimation::SolutionStatus::Float) {
      if (config_.ambiguity.enabled) {
        auto float_snap = float_filter_->snapshot();
        if (float_snap.has_value()) {
          const auto& geom_rows = float_filter_->last_geometry_rows();
          const core::Ecef base_pos = config_.base_station->arp_ecef_m;
          ambiguity::FixOptions fix_opts = config_.ambiguity.options;
          fix_opts.receiver_pair_class = config_.effective_receiver_pair_class();

          ambiguity::FixAttempt attempt = (config_.uses_grouped_solver() ||
                                           config_.residual_atmosphere == "iono_estimated")
              ? ambiguity::attempt_grouped_fix(
                    *float_snap, ekf_sol, geom_rows, base_pos, rover_q, base_q,
                    config_.model, required_multignss_groups(config_),
                    fix_opts)
              : ambiguity::attempt_gps_fix(
                    *float_snap, ekf_sol, geom_rows, base_pos, rover_q, base_q,
                    config_.model, fix_opts);

          if (fix_opts.subset_mode == ambiguity::SubsetMode::Shadow)
            shadow_ = shadow_record(attempt.diagnostics, float_snap->layout, fix_opts.max_search_nodes);
          ekf_sol.s1 = attempt.diagnostics.s1;
          ekf_sol.s2 = attempt.diagnostics.s2;
          ekf_sol.ratio = attempt.diagnostics.ratio;
          ekf_sol.fix_reason = attempt.diagnostics.reason;
          ekf_sol.ambiguity_dimension = static_cast<int>(attempt.diagnostics.dimension);
          ekf_sol.search_nodes_budget = config_.ambiguity.options.max_search_nodes;
          ekf_sol.search_nodes_visited = attempt.diagnostics.nodes;
          copy_group_fix_diagnostics(ekf_sol, attempt.diagnostics);
          copy_candidate_fix_diagnostics(ekf_sol, attempt.diagnostics);
          if (config_.base_station && config_.base_station->info.sigma_ecef_m) {
            const auto& s = *config_.base_station->info.sigma_ecef_m;
            Eigen::Matrix3d b_cov = Eigen::Matrix3d::Zero();
            b_cov(0, 0) = s[0] * s[0];
            b_cov(1, 1) = s[1] * s[1];
            b_cov(2, 2) = s[2] * s[2];
            ekf_sol.base_uncertainty_m2 = b_cov;
          }
          for (const auto& amb : float_snap->layout.ambiguities) {
            ekf_sol.ambiguity_identities.push_back(ambiguity_identity(amb));
          }

          if (attempt.diagnostics.accepted && attempt.fixed.has_value()) {
            estimation::Solution fixed_sol = ekf_sol;
            fixed_sol.status = estimation::SolutionStatus::Fixed;
            fixed_sol.position_ecef_m = attempt.fixed->x.head<3>();
            fixed_sol.position_covariance_m2 = attempt.fixed->covariance.topLeftCorner<3, 3>();
            if (float_snap->layout.kinematic && attempt.fixed->x.size() >= 6) {
              fixed_sol.velocity_ecef_m_s = attempt.fixed->x.segment<3>(3);
            }
            fixed_sol.covariance_condition_note = "conditional_on_integers_and_base";
            if (!attempt.diagnostics.candidates.empty()) {
              const auto& accepted = attempt.diagnostics.candidates.back();
              fixed_sol.fixed_residual_weighted_sse = accepted.fixed_residual_weighted_sse;
              if (accepted.fixed_residual_rows) {
                fixed_sol.fixed_residual_rows = static_cast<int>(*accepted.fixed_residual_rows);
              }
            }
            detail::copy_conditioned_ambiguity_output(
                fixed_sol, float_snap->layout, *attempt.fixed);
            if (fixed_sol.position_ecef_m.has_value()) {
              rover_running_seed_ = fixed_sol.position_ecef_m;
            }
            return fixed_sol;
          }

          if (ekf_sol.position_ecef_m.has_value()) {
            rover_running_seed_ = ekf_sol.position_ecef_m;
          }
          return ekf_sol;
        }

        if (ekf_sol.position_ecef_m.has_value()) {
          rover_running_seed_ = ekf_sol.position_ecef_m;
        }
        return ekf_sol;
      }

      if (ekf_sol.position_ecef_m.has_value()) {
        rover_running_seed_ = ekf_sol.position_ecef_m;
      }
      return ekf_sol;
    }

    if (spp.status == estimation::SolutionStatus::Spp) {
      estimation::Solution degraded = spp;
      for (auto r : ekf_sol.reasons) {
        if (std::find(degraded.reasons.begin(), degraded.reasons.end(), r) == degraded.reasons.end()) {
          degraded.reasons.push_back(r);
        }
      }
      degraded.filter_action = ekf_sol.filter_action;
      degraded.nis = ekf_sol.nis;
      degraded.nis_threshold = ekf_sol.nis_threshold;
      degraded.state_dimension = ekf_sol.state_dimension;
      degraded.reference_satellite = ekf_sol.reference_satellite;
      degraded.ambiguity_count = ekf_sol.ambiguity_count;
      return degraded;
    }

    estimation::Solution inv;
    inv.time = pair.rover->time;
    inv.status = estimation::SolutionStatus::Invalid;
    inv.estimator = std::string(to_string(config_.estimator));
    inv.navigation_policy = std::string(to_string(config_.navigation_policy));
    inv.reasons = ekf_sol.reasons;
    inv.filter_action = ekf_sol.filter_action;
    inv.nis = ekf_sol.nis;
    inv.nis_threshold = ekf_sol.nis_threshold;
    for (auto r : spp.reasons) {
      if (std::find(inv.reasons.begin(), inv.reasons.end(), r) == inv.reasons.end()) {
        inv.reasons.push_back(r);
      }
    }
    return inv;
  }

  // 默认 fallback
  return spp;
}

ProcessOutcome EpochProcessor::process(const sync::PairOutcome& outcome) {
  // PairOutcome 的三条分支统一在这里收口：配对历元进入 prepare/solve，
  // 未配对历元仍更新对应站的弧跟踪并按配置产生降级解或诊断解。
  if (config_.ambiguity.options.subset_mode == ambiguity::SubsetMode::Shadow) {
    shadow_ = shadow_record({}, {}, config_.ambiguity.options.max_search_nodes);
  }
  ProcessOutcome result;
  if (std::holds_alternative<sync::UnpairedBase>(outcome)) {
    const auto& unp_b = std::get<sync::UnpairedBase>(outcome);
    result.unpaired_base = unp_b;
    base_tracker_.observe(*unp_b.base);
    // 不强迫基准站单独生成流动站定位解
    return result;
  }

  if (std::holds_alternative<sync::Unpaired>(outcome)) {
    const auto& unp = std::get<sync::Unpaired>(outcome);
    result.unpaired = unp;

    // 关键修复 R05：未配对历元的流动站观测事实也必须贯穿至 ArcTracker，确保失锁/周跳/重置不丢失！
    rover_tracker_.observe(*unp.rover);

    // 当基站缺失未配对时，对流动站执行独立 SPP 求解作为降级
    auto rover_res = estimation::solve_spp_detailed(*unp.rover, store_, config_, rover_running_seed_);
    if (rover_res.solution.status == estimation::SolutionStatus::Spp &&
        rover_res.solution.position_ecef_m.has_value()) {
      rover_running_seed_ = rover_res.solution.position_ecef_m;
    }

    if (config_.estimator == EstimatorType::CodeDd ||
        config_.estimator == EstimatorType::GpsFloatWls ||
        config_.estimator == EstimatorType::GpsFloatEkf) {
      if (rover_res.solution.status == estimation::SolutionStatus::Spp) {
        estimation::Solution spp = rover_res.solution;
        if (std::find(spp.reasons.begin(), spp.reasons.end(), unp.reason) == spp.reasons.end()) {
          spp.reasons.push_back(unp.reason);
        }
        result.solution = spp;
      } else {
        estimation::Solution inv;
        inv.time = unp.rover->time;
        inv.status = estimation::SolutionStatus::Invalid;
        inv.estimator = std::string(to_string(config_.estimator));
        inv.navigation_policy = std::string(to_string(config_.navigation_policy));
        inv.reasons.push_back(unp.reason);
        for (auto r : rover_res.solution.reasons) {
          if (std::find(inv.reasons.begin(), inv.reasons.end(), r) == inv.reasons.end()) {
            inv.reasons.push_back(r);
          }
        }
        result.solution = inv;
      }
    } else {
      result.solution = rover_res.solution;
    }
    return result;
  }

  const auto& pair = std::get<sync::EpochPair>(outcome);
  last_float_state_for_audit_.reset();
  last_geometry_rows_for_audit_.clear();
  PreparedEpoch prepared = prepare(pair);
  result.solution = solve_prepared(prepared);
  const auto& audit_times = config_.output.preparation.matrix_audit_gpst_seconds;
  if (std::find(audit_times.begin(), audit_times.end(), pair.rover->time.seconds()) !=
      audit_times.end()) {
    MatrixAuditSnapshot audit;
    if (last_float_state_for_audit_.has_value() && config_.base_station.has_value()) {
      const auto& state = *last_float_state_for_audit_;
      audit.layout = state.layout;
      audit.state = state.x;
      audit.ionosphere_prior_sigma_m = config_.ionosphere_prior_sigma_m;
      models::GroupReferences refs;
      for (const auto& ambiguity : state.layout.ambiguities) {
        const auto profile = models::dual_profile(ambiguity.signal.constellation());
        if (!profile.has_value()) continue;
        const auto group = ambiguity.group.value_or(models::DdGroupKey{
            ambiguity.signal.constellation(), profile->first, profile->second,
            ambiguity.bias_class});
        refs.emplace(group, ambiguity.reference);
      }
      try {
        audit.system = models::build_grouped_double_difference(
            last_geometry_rows_for_audit_, state.layout, state.x.head<3>(),
            config_.base_station->arp_ecef_m, &state.x, config_.model, refs);
      } catch (const std::exception& e) {
        audit.error = e.what();
      }
    } else {
      audit.error = "float state unavailable for selected epoch";
    }
    result.matrix_audit = std::move(audit);
  }
  result.prepared = std::move(prepared);
  return result;
}

}  // namespace rtk::engine
