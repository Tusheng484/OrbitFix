#include "rtk/estimation/float_filter.hpp"

#include "rtk/core/time_system.hpp"
#include "rtk/estimation/weighted_ls.hpp"
#include "rtk/models/receiver_model.hpp"

#include "kalman_update.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace rtk::estimation {

namespace {

inline constexpr double kPi = 3.14159265358979323846;

void add_reason_unique(std::vector<Reason>& reasons, Reason r) {
  if (std::find(reasons.begin(), reasons.end(), r) == reasons.end()) {
    reasons.push_back(r);
  }
}

struct StationObs {
  const decode::SignalMeasurement* measurement = nullptr;
  const models::Geometry* geometry = nullptr;
  double tgd_s = 0.0;
};

struct SatDualObs {
  StationObs base_l1;
  StationObs base_l2;
  StationObs rover_l1;
  StationObs rover_l2;

  bool has_full_dual_freq() const noexcept {
    return base_l1.measurement && base_l2.measurement &&
           rover_l1.measurement && rover_l2.measurement &&
           base_l1.geometry && base_l2.geometry &&
           rover_l1.geometry && rover_l2.geometry &&
           base_l1.measurement->pseudorange_m.has_value() &&
           base_l2.measurement->pseudorange_m.has_value() &&
           rover_l1.measurement->pseudorange_m.has_value() &&
           rover_l2.measurement->pseudorange_m.has_value() &&
           *base_l1.measurement->pseudorange_m > 0.0 &&
           *base_l2.measurement->pseudorange_m > 0.0 &&
           *rover_l1.measurement->pseudorange_m > 0.0 &&
           *rover_l2.measurement->pseudorange_m > 0.0 &&
           base_l1.measurement->phase_cycles.has_value() &&
           base_l2.measurement->phase_cycles.has_value() &&
           rover_l1.measurement->phase_cycles.has_value() &&
           rover_l2.measurement->phase_cycles.has_value();
  }
};

double compute_meas_variance(
    const decode::SignalMeasurement& meas,
    double elevation_rad,
    bool is_phase,
    double lambda_m,
    const models::ModelConfig& cfg) {
  // 观测方差按仰角模型计算，elevation_rad 输入为弧度、lambda_m 为米；
  // 码观测直接使用米，载波跟踪 sigma 先从 cycles 换算为米再设方差下限。
  // 低 C/N0 只放大方差，不删除观测，让后续残差门禁决定是否剔除。
  const double sin_el = std::sin(std::max(elevation_rad, 0.0872665));  // 最小 5 度
  double var = 0.0;
  if (is_phase) {
    const double a = cfg.phase_a_m;
    const double b = cfg.phase_b_m;
    var = a * a + (b * b) / (sin_el * sin_el);
    if (meas.tracking.phase_sigma_cycles.has_value() && *meas.tracking.phase_sigma_cycles > 0.0) {
      const double min_sigma = lambda_m * (*meas.tracking.phase_sigma_cycles);
      var = std::max(var, min_sigma * min_sigma);
    }
  } else {
    const double a = cfg.code_a_m;
    const double b = cfg.code_b_m;
    var = a * a + (b * b) / (sin_el * sin_el);
    if (meas.tracking.pseudorange_sigma_m.has_value() && *meas.tracking.pseudorange_sigma_m > 0.0) {
      const double min_sigma = *meas.tracking.pseudorange_sigma_m;
      var = std::max(var, min_sigma * min_sigma);
    }
  }

  if (!meas.cn0_dbhz.has_value() || *meas.cn0_dbhz < cfg.minimum_cn0_dbhz) {
    var *= 4.0;
  }
  return var;
}

std::map<core::SatelliteId, SatDualObs> extract_sat_obs(
    const std::vector<models::StationSignalRow>& geometry_rows) {
  std::map<core::SatelliteId, SatDualObs> result;
  for (const auto& row : geometry_rows) {
    if (row.measurement.satellite.constellation() != core::Constellation::GPS) {
      continue;
    }
    auto& obs = result[row.measurement.satellite];
    const bool is_rover = (row.station_id.role == decode::StationRole::Rover);
    const bool is_l1 = (row.measurement.signal.band() == core::FrequencyBand::L1 &&
                        row.measurement.signal.tracking_code() == core::TrackingCode::CA);
    const bool is_l2 = (row.measurement.signal.band() == core::FrequencyBand::L2 &&
                        row.measurement.signal.tracking_code() == core::TrackingCode::W);

    if (is_rover) {
      if (is_l1) {
        obs.rover_l1.measurement = &row.measurement;
        obs.rover_l1.geometry = &row.geometry;
        obs.rover_l1.tgd_s = row.tgd_s;
      } else if (is_l2) {
        obs.rover_l2.measurement = &row.measurement;
        obs.rover_l2.geometry = &row.geometry;
        obs.rover_l2.tgd_s = row.tgd_s;
      }
    } else {
      if (is_l1) {
        obs.base_l1.measurement = &row.measurement;
        obs.base_l1.geometry = &row.geometry;
        obs.base_l1.tgd_s = row.tgd_s;
      } else if (is_l2) {
        obs.base_l2.measurement = &row.measurement;
        obs.base_l2.geometry = &row.geometry;
        obs.base_l2.tgd_s = row.tgd_s;
      }
    }
  }
  return result;
}

models::DdGroupKey default_group(const models::DualSignalProfile& profile) {
  return models::DdGroupKey{
      profile.constellation, profile.first, profile.second,
      profile.group_bias_class};
}

using GroupedSatObs =
    std::map<models::DdGroupKey, std::map<core::SatelliteId, SatDualObs>>;

GroupedSatObs extract_grouped_sat_obs(
    const std::vector<models::StationSignalRow>& geometry_rows) {
  GroupedSatObs result;
  for (const auto& row : geometry_rows) {
    const auto profile = models::dual_profile(row.measurement.satellite.constellation());
    if (!profile.has_value()) continue;
    const auto group = default_group(*profile);
    auto& obs = result[group][row.measurement.satellite];
    const bool rover = row.station_id.role == decode::StationRole::Rover;
    StationObs* destination = nullptr;
    if (rover && row.measurement.signal == profile->first) destination = &obs.rover_l1;
    if (rover && row.measurement.signal == profile->second) destination = &obs.rover_l2;
    if (!rover && row.measurement.signal == profile->first) destination = &obs.base_l1;
    if (!rover && row.measurement.signal == profile->second) destination = &obs.base_l2;
    if (destination == nullptr) continue;
    destination->measurement = &row.measurement;
    destination->geometry = &row.geometry;
    destination->tgd_s = row.tgd_s;
  }
  return result;
}

bool ambiguity_in_group(const AmbiguityKey& ambiguity,
                        const models::DdGroupKey& group) {
  if (ambiguity.group.has_value()) return *ambiguity.group == group;
  return ambiguity.signal.constellation() == group.constellation &&
         (ambiguity.signal == group.first || ambiguity.signal == group.second);
}

void fill_group_diagnostics(Solution& solution,
                            const StateLayout& layout,
                            const models::GroupReferences& references,
                            const std::string& exclusion_reason = {}) {
  solution.group_diagnostics.clear();
  for (const auto& group : layout.groups) {
    GroupSolutionDiagnostics diagnostic;
    diagnostic.group =
        std::string(1, core::constellation_code(group.constellation)) + ":" +
        group.bias_class;
    if (const auto reference = references.find(group); reference != references.end()) {
      diagnostic.reference = reference->second;
    }
    std::set<core::SatelliteId> targets;
    for (const auto& ambiguity : layout.ambiguities) {
      if (ambiguity_in_group(ambiguity, group)) targets.insert(ambiguity.target);
    }
    diagnostic.satellite_count = targets.empty() ? 0 : 1 + static_cast<int>(targets.size());
    diagnostic.integer_dimension = static_cast<int>(layout.group_ambiguity_columns(group).size());
    diagnostic.exclusion_reason = exclusion_reason;
    solution.group_diagnostics.push_back(std::move(diagnostic));
  }
}

struct PairCandidate {
  core::SatelliteId sat;
  std::shared_ptr<const navigation::BroadcastEphemeris> eph;
  decode::SignalMeasurement base_m1;
  decode::SignalMeasurement base_m2;
  decode::SignalMeasurement rover_m1;
  decode::SignalMeasurement rover_m2;
};

bool initialization_quality_passes(const engine::SolveConfig& config,
                                   const Solution& initialized) {
  if (config.initialization_max_code_rms_m &&
      (!initialized.fit.code_rms_m ||
       *initialized.fit.code_rms_m > *config.initialization_max_code_rms_m)) {
    return false;
  }
  if (config.initialization_max_phase_rms_m &&
      (!initialized.fit.phase_rms_m ||
       *initialized.fit.phase_rms_m > *config.initialization_max_phase_rms_m)) {
    return false;
  }
  return true;
}

}  // namespace

FloatFilter::FloatFilter(const engine::SolveConfig& cfg)
    : config_(cfg) {
  // 将解算配置冻结为滤波器本地预测参数；构造时即校验 q、采样周期和重置
  // 间隔，避免在历元处理中才因非法过程噪声进入矩阵运算。
  pred_config_.process_noise_accel = config_.process_noise_accel_m2_s3;
  pred_config_.ionosphere_rw_m2_per_s = config_.ionosphere_rw_m2_per_s;
  pred_config_.position_process_noise_m2_per_s = config_.position_process_noise_m2_per_s;
  pred_config_.ambiguity_process_noise_cycles2_per_s =
      config_.ambiguity_process_noise_cycles2_per_s;
  if (config_.sample_interval_s > 0.0) {
    pred_config_.sample_interval_s = config_.sample_interval_s;
    pred_config_.reset_gap_s = config_.reset_gap_s > 0.0
                                   ? config_.reset_gap_s
                                   : std::max(5.0, 2.0 * config_.sample_interval_s);
  } else {
    pred_config_.sample_interval_s = 1.0;
    pred_config_.reset_gap_s = config_.reset_gap_s > 0.0 ? config_.reset_gap_s : 5.0;
  }
  validate_prediction_config(pred_config_);

  quality::ReferenceSelectorConfig sel_cfg;
  sel_cfg.min_elevation_rad = config_.model.elevation_deg * kPi / 180.0;
  ref_selector_ = quality::ReferenceSelector(sel_cfg);
  grouped_ref_selector_ = quality::GroupedReferenceSelector(sel_cfg);
}

void FloatFilter::reset(std::string_view reason) {
  // reset 同时清除数值状态、协方差、时间顺序游标和参考星选择器；下一历元
  // 必须重新通过 WLS 初始化，不能复用旧模糊度的估值和协方差。ArcId 仍由
  // 外部质量快照提供，不能把 reset 解读为弧身份必然改变。
  committed_.reset();
  grouped_initialization_time_.reset();
  has_seen_epoch_ = false;
  last_seen_time_ = core::GnssTime{};
  ref_selector_.reset();
  grouped_ref_selector_.reset();
  reference_overrides_.clear();
  last_diag_ = FilterStepDiagnostics{};
  last_diag_.action = std::string("reset:") + std::string(reason);
}

bool FloatFilter::is_initialized() const noexcept {
  return committed_.has_value();
}

std::optional<FloatState> FloatFilter::snapshot() const {
  return committed_;
}

const FilterStepDiagnostics& FloatFilter::last_diagnostics() const noexcept {
  return last_diag_;
}

Solution FloatFilter::process_grouped(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality,
    const std::optional<quality::GroupReferenceDecisions>& reference_decisions,
    const core::Ecef& rover_seed,
    const std::string& base_coord_id) {
  // 多系统路径按 DdGroupKey 逐组维护参考星和弧段，再在共享位置状态上
  // 进行联合 EKF 更新。候选状态在提交前保持局部，便于质量失败时回滚。
  last_diag_ = FilterStepDiagnostics{};
  last_geometry_rows_ = geometry_rows;
  Solution solution;
  solution.time = epoch_time;
  solution.estimator = "multignss_float_ekf";
  solution.state_model = config_.mode != engine::PositioningMode::Kinematic
                             ? "static_ekf"
                             : (config_.dynamic_position_model == engine::DynamicPositionModel::WhiteNoisePosition
                                    ? "white_noise_position" : "velocity_ekf");
  solution.status = SolutionStatus::Invalid;
  solution.base_coordinate_id = base_coord_id;

  if (!base_pos.allFinite() || base_pos.norm() <= 1000.0) {
    add_reason_unique(solution.reasons, Reason::BaseMissing);
    return solution;
  }
  if ((!rover_seed.allFinite() || rover_seed.norm() <= 1000.0) && !committed_.has_value()) {
    add_reason_unique(solution.reasons, Reason::SeedMissing);
    return solution;
  }
  if (has_seen_epoch_ && !(last_seen_time_ < epoch_time)) {
    add_reason_unique(solution.reasons, Reason::LateEpoch);
    return solution;
  }
  last_seen_time_ = epoch_time;
  has_seen_epoch_ = true;

  for (const auto& row : geometry_rows) {
    const auto& measurement = row.measurement;
    if ((measurement.phase_cycles && !std::isfinite(*measurement.phase_cycles)) ||
        (measurement.pseudorange_m && !std::isfinite(*measurement.pseudorange_m))) {
      add_reason_unique(solution.reasons, Reason::NumericFailure);
      solution.filter_action = "rollback";
      last_diag_.action = "rollback_numeric_failure";
      return solution;
    }
  }

  const auto grouped_observations = extract_grouped_sat_obs(geometry_rows);
  const bool check_quality = !base_quality.records.empty() || !rover_quality.records.empty();
  const double minimum_elevation = config_.model.elevation_deg * (kPi / 180.0);
  std::map<models::DdGroupKey, std::vector<core::SatelliteId>> qualified;
  for (const auto& [group, observations] : grouped_observations) {
    for (const auto& [satellite, obs] : observations) {
      if (!obs.has_full_dual_freq()) continue;
      if (check_quality &&
          (!base_quality.has_valid_phase(satellite, group.first) ||
           !base_quality.has_valid_phase(satellite, group.second) ||
           !rover_quality.has_valid_phase(satellite, group.first) ||
           !rover_quality.has_valid_phase(satellite, group.second))) {
        continue;
      }
      const double base_elevation =
          std::min(obs.base_l1.geometry->elevation_rad, obs.base_l2.geometry->elevation_rad);
      const double rover_elevation =
          std::min(obs.rover_l1.geometry->elevation_rad, obs.rover_l2.geometry->elevation_rad);
      if (std::min(base_elevation, rover_elevation) >= minimum_elevation) {
        qualified[group].push_back(satellite);
      }
    }
  }

  auto candidate_selector = grouped_ref_selector_;
  auto decisions = candidate_selector.select(base_quality, rover_quality, geometry_rows);
  std::set<models::DdGroupKey> explicit_reference_groups;
  if (reference_decisions.has_value()) {
    for (const auto& [group, decision] : *reference_decisions) {
      decisions.insert_or_assign(group, decision);
      explicit_reference_groups.insert(group);
    }
  }
  for (const auto& [group, reference] : reference_overrides_) {
    if (reference_decisions.has_value() && reference_decisions->count(group) != 0) continue;
    std::optional<core::SatelliteId> previous;
    if (committed_.has_value()) {
      for (const auto& ambiguity : committed_->layout.ambiguities) {
        if (ambiguity_in_group(ambiguity, group)) {
          previous = ambiguity.reference;
          break;
        }
      }
    }
    quality::ReferenceDecision override_decision;
    override_decision.current = reference;
    override_decision.previous = previous;
    override_decision.action = previous.has_value() && *previous != reference
                                   ? quality::ReferenceAction::Change
                                   : quality::ReferenceAction::Keep;
    decisions.insert_or_assign(group, override_decision);
  }

  models::GroupReferences references;
  for (const auto& [group, decision] : decisions) {
    if (!decision.current.has_value()) continue;
    const auto qualified_it = qualified.find(group);
    if (qualified_it == qualified.end() ||
        std::find(qualified_it->second.begin(), qualified_it->second.end(),
                  *decision.current) == qualified_it->second.end()) {
      continue;
    }
    references.emplace(group, *decision.current);
  }

  if (!committed_.has_value()) {
    std::vector<models::StationSignalRow> initialization_rows;
    initialization_rows.reserve(geometry_rows.size());
    for (const auto& row : geometry_rows) {
      const auto profile = models::dual_profile(row.measurement.satellite.constellation());
      if (!profile.has_value()) continue;
      const auto group = default_group(*profile);
      const auto qualified_it = qualified.find(group);
      if (references.count(group) != 0 && qualified_it != qualified.end() &&
          std::find(qualified_it->second.begin(), qualified_it->second.end(),
                    row.measurement.satellite) != qualified_it->second.end()) {
        initialization_rows.push_back(row);
      }
    }
    auto initialized = solve_grouped_float_wls(
        initialization_rows, epoch_time, base_pos, rover_seed, config_.model,
        references, base_coord_id, config_.residual_atmosphere,
        config_.ionosphere_prior_sigma_m,
        check_quality ? &base_quality : nullptr,
        check_quality ? &rover_quality : nullptr,
        base_quality.station.source, rover_quality.station.source);
    if (initialized.solution.status != SolutionStatus::Float || !initialized.state.has_value()) {
      return initialized.solution;
    }
    if (!initialization_quality_passes(config_, initialized.solution)) {
      add_reason_unique(solution.reasons, Reason::QualityRejected);
      solution.filter_action = "rollback_initialization_quality";
      return solution;
    }
    FloatState state = *initialized.state;
    if (config_.mode == engine::PositioningMode::Kinematic &&
        config_.dynamic_position_model == engine::DynamicPositionModel::Velocity) {
      const int nonpos_count = state.layout.size() - 3;
      Eigen::VectorXd dynamic_x = Eigen::VectorXd::Zero(6 + nonpos_count);
      dynamic_x.head<3>() = state.x.head<3>();
      dynamic_x.tail(nonpos_count) = state.x.tail(nonpos_count);
      Eigen::MatrixXd dynamic_covariance =
          Eigen::MatrixXd::Zero(6 + nonpos_count, 6 + nonpos_count);
      dynamic_covariance.topLeftCorner<3, 3>() = state.covariance.topLeftCorner<3, 3>();
      dynamic_covariance.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * 900.0;
      dynamic_covariance.block(0, 6, 3, nonpos_count) =
          state.covariance.block(0, 3, 3, nonpos_count);
      dynamic_covariance.block(6, 0, nonpos_count, 3) =
          state.covariance.block(3, 0, nonpos_count, 3);
      dynamic_covariance.bottomRightCorner(nonpos_count, nonpos_count) =
          state.covariance.bottomRightCorner(nonpos_count, nonpos_count);
      state.layout.kinematic = true;
      state.x = std::move(dynamic_x);
      state.covariance = std::move(dynamic_covariance);
    }
    for (auto& ambiguity : state.layout.ambiguities) {
      if (auto arc = base_quality.get_arc_id(ambiguity.target, ambiguity.signal))
        ambiguity.target_base = *arc;
      if (auto arc = rover_quality.get_arc_id(ambiguity.target, ambiguity.signal))
        ambiguity.target_rover = *arc;
      if (auto arc = base_quality.get_arc_id(ambiguity.reference, ambiguity.signal))
        ambiguity.reference_base = *arc;
      if (auto arc = rover_quality.get_arc_id(ambiguity.reference, ambiguity.signal))
        ambiguity.reference_rover = *arc;
    }
    committed_ = state;
    grouped_initialization_time_ = epoch_time;
    grouped_ref_selector_ = candidate_selector;
    solution = initialized.solution;
    solution.estimator = "multignss_float_ekf";
    solution.filter_action = "initialize_wls";
    solution.state_dimension = state.layout.size();
    fill_group_diagnostics(solution, state.layout, references);
    if (state.layout.kinematic) solution.velocity_ecef_m_s = state.x.segment<3>(3);
    last_diag_.action = solution.filter_action;
    last_diag_.state_dim = static_cast<std::size_t>(state.layout.size());
    last_diag_.num_ambiguities = state.layout.ambiguities.size();
    if (!references.empty()) last_diag_.reference_sat = references.begin()->second;
    return solution;
  }

  const double dt = core::seconds_between(epoch_time, committed_->time);
  if (dt <= 0.0) {
    add_reason_unique(solution.reasons, Reason::LateEpoch);
    return solution;
  }
  if (dt > pred_config_.reset_gap_s) {
    reset("gap_exceeded");
    return process_grouped(geometry_rows, epoch_time, base_pos, base_quality,
                           rover_quality, reference_decisions, rover_seed, base_coord_id);
  }
  auto predicted = predict(*committed_, epoch_time, pred_config_);
  if (!predicted.has_value()) {
    reset("predict_failed");
    return process_grouped(geometry_rows, epoch_time, base_pos, base_quality,
                           rover_quality, reference_decisions, rover_seed, base_coord_id);
  }
  FloatState candidate = *predicted;
  if (config_.mode == engine::PositioningMode::Kinematic &&
      config_.dynamic_position_model == engine::DynamicPositionModel::WhiteNoisePosition) {
    if (rover_seed.allFinite() && rover_seed.norm() > 1000.0) {
      candidate.x.head<3>() = rover_seed;
    }
    candidate.covariance.topRows(3).setZero();
    candidate.covariance.leftCols(3).setZero();
    candidate.covariance.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 900.0;
  }

  // 每组独立处理参考切换或失效；其它组与运动状态始终保留。
  for (const auto& [group, decision] : decisions) {
    const bool group_exists = std::any_of(
        candidate.layout.ambiguities.begin(), candidate.layout.ambiguities.end(),
        [&](const AmbiguityKey& ambiguity) { return ambiguity_in_group(ambiguity, group); });
    if (decision.action == quality::ReferenceAction::ResetGroup) {
      candidate = *transform_group_reference(candidate, group, decision);
      continue;
    }
    if (decision.action == quality::ReferenceAction::Change && group_exists &&
        decision.previous.has_value()) {
      const auto transformed = check_quality
                                   ? transform_group_reference(candidate, group, decision,
                                                               base_quality, rover_quality)
                                   : transform_group_reference(candidate, group, decision);
      if (!transformed.has_value()) {
        quality::ReferenceDecision reset_decision = decision;
        reset_decision.action = quality::ReferenceAction::ResetGroup;
        candidate = *transform_group_reference(candidate, group, reset_decision);
      } else {
        candidate = *transformed;
      }
    }
  }

  // 移除失锁目标；按“组+卫星”成对删除双频键，避免残留单频重复键。
  std::set<std::pair<models::DdGroupKey, core::SatelliteId>> remove_targets;
  for (const auto& ambiguity : candidate.layout.ambiguities) {
    if (!ambiguity.group.has_value()) continue;
    const auto& group = *ambiguity.group;
    const auto qualified_it = qualified.find(group);
    bool valid = qualified_it != qualified.end() &&
                 std::find(qualified_it->second.begin(), qualified_it->second.end(),
                           ambiguity.target) != qualified_it->second.end();
    if (valid && check_quality) {
      const auto* base_target = base_quality.find(ambiguity.target, ambiguity.signal);
      const auto* rover_target = rover_quality.find(ambiguity.target, ambiguity.signal);
      valid = base_target && rover_target && base_target->is_valid && rover_target->is_valid &&
              (base_target->status == quality::ArcStatus::Continuous || base_target->status == quality::ArcStatus::NewArc) &&
              (rover_target->status == quality::ArcStatus::Continuous || rover_target->status == quality::ArcStatus::NewArc) &&
              base_target->arc_id == std::optional<decode::ArcId>{ambiguity.target_base} &&
              rover_target->arc_id == std::optional<decode::ArcId>{ambiguity.target_rover};
    }
    if (!valid) remove_targets.emplace(group, ambiguity.target);
  }
  if (!remove_targets.empty()) {
    std::vector<AmbiguityKey> remove;
    for (const auto& ambiguity : candidate.layout.ambiguities) {
      if (ambiguity.group.has_value() &&
          remove_targets.count({*ambiguity.group, ambiguity.target}) != 0) {
        remove.push_back(ambiguity);
      }
    }
    candidate = remove_ambiguities(candidate, remove);
  }

  struct NewTarget {
    models::DdGroupKey group;
    core::SatelliteId satellite;
  };
  std::vector<NewTarget> new_targets;
  std::vector<AmbiguityKey> new_arc_keys;
  std::set<models::DdGroupKey> groups_with_new_arcs;
  for (const auto& [group, satellites] : qualified) {
    const auto reference_it = references.find(group);
    if (reference_it == references.end()) continue;
    for (const auto& satellite : satellites) {
      if (satellite == reference_it->second) continue;
      bool has_first = false;
      bool has_second = false;
      for (const auto& ambiguity : candidate.layout.ambiguities) {
        if (ambiguity_in_group(ambiguity, group) && ambiguity.target == satellite) {
          has_first = has_first || ambiguity.signal == group.first;
          has_second = has_second || ambiguity.signal == group.second;
        }
      }
      if (!has_first || !has_second) {
        new_targets.push_back({group, satellite});
        groups_with_new_arcs.insert(group);
      }
    }
  }

  if (!new_targets.empty()) {
    std::vector<AmbiguityKey> keys;
    std::vector<double> values;
    std::vector<double> variances;
    std::vector<models::IonosphereKey> iono_keys;
    std::vector<double> iono_values;
    std::vector<Eigen::Matrix3d> target_cov3;
    std::map<std::pair<models::DdGroupKey, core::SignalId>, double> ref_amb_covariances;

    for (const auto& target : new_targets) {
      const auto& observations = grouped_observations.at(target.group);
      const auto& obs = observations.at(target.satellite);
      const auto reference = references.at(target.group);
      const auto ref_it = observations.find(reference);
      if (ref_it == observations.end() || !ref_it->second.has_full_dual_freq()) continue;
      const auto& ref = ref_it->second;
      const auto profile = *models::dual_profile(target.group.constellation);

      double var_dd_p1 = 0.0, var_dd_l1 = 0.0;
      double var_dd_p2 = 0.0, var_dd_l2 = 0.0;
      double val1 = 0.0, val2 = 0.0;
      std::optional<AmbiguityKey> amb_key1;
      std::optional<AmbiguityKey> amb_key2;

      for (int frequency_index = 0; frequency_index < 2; ++frequency_index) {
        const auto signal = frequency_index == 0 ? profile.first : profile.second;
        const double wavelength = frequency_index == 0
                                      ? profile.first_wavelength_m()
                                      : profile.second_wavelength_m();
        const StationObs& base_obs = frequency_index == 0 ? obs.base_l1 : obs.base_l2;
        const StationObs& rover_obs = frequency_index == 0 ? obs.rover_l1 : obs.rover_l2;
        const StationObs& base_ref = frequency_index == 0 ? ref.base_l1 : ref.base_l2;
        const StationObs& rover_ref = frequency_index == 0 ? ref.rover_l1 : ref.rover_l2;
        const double phase_dd =
            (*rover_obs.measurement->phase_cycles - *base_obs.measurement->phase_cycles) -
            (*rover_ref.measurement->phase_cycles - *base_ref.measurement->phase_cycles);
        const double code_dd =
            (*rover_obs.measurement->pseudorange_m - *base_obs.measurement->pseudorange_m) -
            (*rover_ref.measurement->pseudorange_m - *base_ref.measurement->pseudorange_m);
        const double ambiguity_val = phase_dd - code_dd / wavelength;

        const double phase_variance =
            compute_meas_variance(*rover_obs.measurement, rover_obs.geometry->elevation_rad,
                                  true, wavelength, config_.model) +
            compute_meas_variance(*base_obs.measurement, base_obs.geometry->elevation_rad,
                                  true, wavelength, config_.model) +
            compute_meas_variance(*rover_ref.measurement, rover_ref.geometry->elevation_rad,
                                  true, wavelength, config_.model) +
            compute_meas_variance(*base_ref.measurement, base_ref.geometry->elevation_rad,
                                  true, wavelength, config_.model);
        const double code_variance =
            compute_meas_variance(*rover_obs.measurement, rover_obs.geometry->elevation_rad,
                                  false, wavelength, config_.model) +
            compute_meas_variance(*base_obs.measurement, base_obs.geometry->elevation_rad,
                                  false, wavelength, config_.model) +
            compute_meas_variance(*rover_ref.measurement, rover_ref.geometry->elevation_rad,
                                  false, wavelength, config_.model) +
            compute_meas_variance(*base_ref.measurement, base_ref.geometry->elevation_rad,
                                  false, wavelength, config_.model);

        const double ref_phase_var =
            compute_meas_variance(*rover_ref.measurement, rover_ref.geometry->elevation_rad,
                                  true, wavelength, config_.model) +
            compute_meas_variance(*base_ref.measurement, base_ref.geometry->elevation_rad,
                                  true, wavelength, config_.model);
        const double ref_code_var =
            compute_meas_variance(*rover_ref.measurement, rover_ref.geometry->elevation_rad,
                                  false, wavelength, config_.model) +
            compute_meas_variance(*base_ref.measurement, base_ref.geometry->elevation_rad,
                                  false, wavelength, config_.model);
        ref_amb_covariances[{target.group, signal}] = (ref_phase_var + ref_code_var) / (wavelength * wavelength);

        const decode::StationId base_station = base_quality.station.source.empty()
                                                   ? decode::StationId{decode::StationRole::Base, "base"}
                                                   : base_quality.station;
        const decode::StationId rover_station = rover_quality.station.source.empty()
                                                    ? decode::StationId{decode::StationRole::Rover, "rover"}
                                                    : rover_quality.station;
        decode::ArcId target_base{base_station, target.satellite, signal, 1};
        decode::ArcId target_rover{rover_station, target.satellite, signal, 1};
        decode::ArcId reference_base{base_station, reference, signal, 1};
        decode::ArcId reference_rover{rover_station, reference, signal, 1};
        if (auto arc = base_quality.get_arc_id(target.satellite, signal)) target_base = *arc;
        if (auto arc = rover_quality.get_arc_id(target.satellite, signal)) target_rover = *arc;
        if (auto arc = base_quality.get_arc_id(reference, signal)) reference_base = *arc;
        if (auto arc = rover_quality.get_arc_id(reference, signal)) reference_rover = *arc;
        AmbiguityKey amb_key(signal, target.satellite, reference, target_base, target_rover,
                             reference_base, reference_rover,
                             models::default_signal_bias_class(signal), target.group);

        if (frequency_index == 0) {
          var_dd_p1 = code_variance;
          var_dd_l1 = phase_variance;
          val1 = ambiguity_val;
          amb_key1.emplace(std::move(amb_key));
        } else {
          var_dd_p2 = code_variance;
          var_dd_l2 = phase_variance;
          val2 = ambiguity_val;
          amb_key2.emplace(std::move(amb_key));
        }
      }

      if (!amb_key1.has_value() || !amb_key2.has_value()) continue;

      keys.push_back(*amb_key1);
      values.push_back(val1);
      const double l1_wavelength = profile.first_wavelength_m();
      variances.push_back((var_dd_l1 + var_dd_p1) / (l1_wavelength * l1_wavelength));

      keys.push_back(*amb_key2);
      values.push_back(val2);
      const double l2_wavelength = profile.second_wavelength_m();
      variances.push_back((var_dd_l2 + var_dd_p2) / (l2_wavelength * l2_wavelength));

      if (config_.residual_atmosphere == "iono_estimated") {
        iono_keys.emplace_back(target.group, target.satellite, reference);
        iono_values.push_back(0.0);
        const double gamma = models::ionosphere_gamma(profile);
        const double var_i = config_.ionosphere_prior_sigma_m * config_.ionosphere_prior_sigma_m;
        auto arc_cov = models::compute_single_target_arc_init_covariance(
            var_dd_p1, var_dd_p2, var_dd_l1, var_dd_l2,
            l1_wavelength, l2_wavelength, gamma, var_i);
        target_cov3.push_back(arc_cov.covariance);
      }
    }

    if (!keys.empty()) {
      new_arc_keys = keys;
      const int pos_size = candidate.layout.num_pos_states();
      const int old_num_amb = candidate.layout.num_ambiguities();
      const int old_num_iono = candidate.layout.num_ionospheres();
      const int added_amb = static_cast<int>(keys.size());
      const int added_iono = static_cast<int>(iono_keys.size());
      const int new_total = pos_size + old_num_amb + added_amb + old_num_iono + added_iono;

      Eigen::VectorXd augmented_x = Eigen::VectorXd::Zero(new_total);
      augmented_x.head(pos_size) = candidate.x.head(pos_size);
      augmented_x.segment(pos_size, old_num_amb) = candidate.x.segment(pos_size, old_num_amb);
      for (int i = 0; i < added_amb; ++i) {
        augmented_x(pos_size + old_num_amb + i) = values[static_cast<std::size_t>(i)];
      }
      const int old_iono_base = pos_size + old_num_amb;
      const int new_iono_base = pos_size + old_num_amb + added_amb;
      if (old_num_iono > 0) {
        augmented_x.segment(new_iono_base, old_num_iono) =
            candidate.x.segment(old_iono_base, old_num_iono);
      }
      for (int i = 0; i < added_iono; ++i) {
        augmented_x(new_iono_base + old_num_iono + i) = iono_values[static_cast<std::size_t>(i)];
      }

      Eigen::MatrixXd augmented_covariance = Eigen::MatrixXd::Zero(new_total, new_total);
      augmented_covariance.block(0, 0, pos_size, pos_size) =
          candidate.covariance.block(0, 0, pos_size, pos_size);
      augmented_covariance.block(0, pos_size, pos_size, old_num_amb) =
          candidate.covariance.block(0, pos_size, pos_size, old_num_amb);
      augmented_covariance.block(pos_size, 0, old_num_amb, pos_size) =
          candidate.covariance.block(pos_size, 0, old_num_amb, pos_size);
      augmented_covariance.block(pos_size, pos_size, old_num_amb, old_num_amb) =
          candidate.covariance.block(pos_size, pos_size, old_num_amb, old_num_amb);

      if (old_num_iono > 0) {
        augmented_covariance.block(0, new_iono_base, pos_size, old_num_iono) =
            candidate.covariance.block(0, old_iono_base, pos_size, old_num_iono);
        augmented_covariance.block(new_iono_base, 0, old_num_iono, pos_size) =
            candidate.covariance.block(old_iono_base, 0, old_num_iono, pos_size);
        augmented_covariance.block(pos_size, new_iono_base, old_num_amb, old_num_iono) =
            candidate.covariance.block(pos_size, old_iono_base, old_num_amb, old_num_iono);
        augmented_covariance.block(new_iono_base, pos_size, old_num_iono, old_num_amb) =
            candidate.covariance.block(old_iono_base, pos_size, old_num_iono, old_num_amb);
        augmented_covariance.block(new_iono_base, new_iono_base, old_num_iono, old_num_iono) =
            candidate.covariance.block(old_iono_base, old_iono_base, old_num_iono, old_num_iono);
      }

      if (config_.residual_atmosphere != "iono_estimated") {
        for (int i = 0; i < added_amb; ++i) {
          augmented_covariance(pos_size + old_num_amb + i, pos_size + old_num_amb + i) =
              variances[static_cast<std::size_t>(i)];
        }
        for (int i = 0; i < added_amb; ++i) {
          for (int j = i + 1; j < added_amb; ++j) {
            const auto& k_i = keys[static_cast<std::size_t>(i)];
            const auto& k_j = keys[static_cast<std::size_t>(j)];
            if (k_i.group.has_value() && k_j.group.has_value() &&
                *k_i.group == *k_j.group && k_i.signal == k_j.signal) {
              const auto cov_it = ref_amb_covariances.find({*k_i.group, k_i.signal});
              if (cov_it != ref_amb_covariances.end()) {
                const double cov_val = cov_it->second;
                augmented_covariance(pos_size + old_num_amb + i, pos_size + old_num_amb + j) = cov_val;
                augmented_covariance(pos_size + old_num_amb + j, pos_size + old_num_amb + i) = cov_val;
              }
            }
          }
        }
      } else {
        for (int t = 0; t < added_iono; ++t) {
          const int idx_a1 = pos_size + old_num_amb + 2 * t;
          const int idx_a2 = pos_size + old_num_amb + 2 * t + 1;
          const int idx_iono = new_iono_base + old_num_iono + t;
          const auto& cov3 = target_cov3[static_cast<std::size_t>(t)];
          augmented_covariance(idx_a1, idx_a1) = cov3(0, 0);
          augmented_covariance(idx_a1, idx_a2) = cov3(0, 1);
          augmented_covariance(idx_a2, idx_a1) = cov3(1, 0);
          augmented_covariance(idx_a2, idx_a2) = cov3(1, 1);
          augmented_covariance(idx_a1, idx_iono) = cov3(0, 2);
          augmented_covariance(idx_iono, idx_a1) = cov3(2, 0);
          augmented_covariance(idx_a2, idx_iono) = cov3(1, 2);
          augmented_covariance(idx_iono, idx_a2) = cov3(2, 1);
          augmented_covariance(idx_iono, idx_iono) = cov3(2, 2);
        }
        // 各目标的 I 先验相互独立；同组同频 DD(P/L) 却共享参考星的
        // 单差噪声。完整批量雅可比的非对角块仅在对应模糊度上非零。
        for (int i = 0; i < added_amb; ++i) {
          for (int j = i + 1; j < added_amb; ++j) {
            const auto& a = keys[static_cast<std::size_t>(i)];
            const auto& b = keys[static_cast<std::size_t>(j)];
            if (!a.group.has_value() || !b.group.has_value() ||
                *a.group != *b.group || a.target == b.target || a.signal != b.signal) {
              continue;
            }
            const auto ref = ref_amb_covariances.find({*a.group, a.signal});
            if (ref == ref_amb_covariances.end()) continue;
            const int col_i = pos_size + old_num_amb + i;
            const int col_j = pos_size + old_num_amb + j;
            augmented_covariance(col_i, col_j) = ref->second;
            augmented_covariance(col_j, col_i) = ref->second;
          }
        }
      }

      candidate.layout.ambiguities.insert(candidate.layout.ambiguities.end(), keys.begin(), keys.end());
      if (!iono_keys.empty()) {
        candidate.layout.ionospheres.insert(candidate.layout.ionospheres.end(),
                                            iono_keys.begin(), iono_keys.end());
      }
      for (const auto& key : keys) {
        if (key.group.has_value() &&
            std::find(candidate.layout.groups.begin(), candidate.layout.groups.end(), *key.group) ==
                candidate.layout.groups.end()) {
          candidate.layout.groups.push_back(*key.group);
        }
      }
      std::sort(candidate.layout.groups.begin(), candidate.layout.groups.end());
      candidate.x = std::move(augmented_x);
      candidate.covariance = std::move(augmented_covariance);
      candidate.time = epoch_time;
      if (!candidate.x.allFinite() || !candidate.covariance.allFinite() ||
          Eigen::LLT<Eigen::MatrixXd>(candidate.covariance).info() != Eigen::Success) {
        add_reason_unique(solution.reasons, Reason::NumericFailure);
        solution.filter_action = "rollback";
        return solution;
      }
    }
  }

  models::GroupReferences update_references;
  models::GroupTargetSelections mature_targets;
  for (const auto& group : candidate.layout.groups) {
    const auto ref = references.find(group);
    if (ref == references.end()) continue;
    std::set<core::SatelliteId> mature;
    for (const auto& ambiguity : candidate.layout.ambiguities) {
      if (!ambiguity_in_group(ambiguity, group) || ambiguity.target == ref->second) continue;
      const bool initialized_this_epoch = std::any_of(new_targets.begin(), new_targets.end(),
          [&](const auto& target) {
            return target.group == group && target.satellite == ambiguity.target;
          });
      if (!initialized_this_epoch) mature.insert(ambiguity.target);
    }
    if (!mature.empty()) {
      update_references.emplace(group, ref->second);
      mature_targets[group] = {mature.begin(), mature.end()};
    }
  }
  if (candidate.layout.num_ambiguities() < 6 || update_references.empty()) {
    if (!groups_with_new_arcs.empty() && candidate.layout.num_ambiguities() >= 6) {
      committed_ = candidate;
      grouped_ref_selector_ = candidate_selector;
      solution.status = SolutionStatus::Float;
      solution.position_ecef_m = candidate.x.head<3>();
      solution.predicted_position_ecef_m = candidate.x.head<3>();
      solution.position_covariance_m2 = candidate.covariance.topLeftCorner<3, 3>();
      solution.ambiguity_count = candidate.layout.num_ambiguities();
      solution.state_dimension = candidate.layout.size();
      solution.filter_action = "augment_new_arcs";
      fill_group_diagnostics(solution, candidate.layout, references, "initializing_new_arc");
      last_diag_.action = solution.filter_action;
      last_diag_.state_dim = static_cast<std::size_t>(candidate.layout.size());
      last_diag_.num_ambiguities = candidate.layout.ambiguities.size();
      return solution;
    }
    add_reason_unique(solution.reasons, Reason::InsufficientGeometry);
    solution.filter_action = "insufficient_geometry";
    solution.position_ecef_m = candidate.x.head<3>();
    return solution;
  }

  models::DdSystem dd;
  Eigen::VectorXd posterior_x;
  Eigen::MatrixXd posterior_covariance;
  double nis = 0.0;
  double nis_threshold = 0.0;
  std::vector<models::DdRowId> excluded_rows;
  bool update_ready = false;
  bool insufficient_measurements = false;
  models::GroupReferences locally_rebased_references;
  for (int retry = 0; retry <= 3; ++retry) {
    try {
      dd = models::build_grouped_double_difference(
          geometry_rows, candidate.layout, candidate.x.head<3>(), base_pos,
          &candidate.x, config_.model, update_references, &mature_targets);
    } catch (const std::exception&) {
      break;
    }
    if (dd.residual_m.size() < (groups_with_new_arcs.empty() ? 12 : 4)) {
      insufficient_measurements = true;
      break;
    }

    // 新弧 Nhat=(Ldd-Pdd)/lambda 与本历元成熟 DD 行共用参考站单差噪声。
    // Cov(e_prior,v) 的 I 行为零；不同频率/类型只在共享参考原始观测时相关。
    Eigen::MatrixXd state_measurement_cross;
    if (!new_arc_keys.empty()) {
      state_measurement_cross.setZero(candidate.layout.size(), dd.residual_m.size());
    }
    for (const auto& key : new_arc_keys) {
      if (!key.group.has_value()) continue;
      const int state_col = candidate.layout.ambiguity_column(key);
      if (state_col < 0) continue;
      const auto profile = models::dual_profile(key.signal.constellation());
      if (!profile.has_value()) continue;
      const double wavelength = key.signal == profile->first
                                    ? profile->first_wavelength_m()
                                    : profile->second_wavelength_m();
      const auto group_obs = grouped_observations.find(*key.group);
      if (group_obs == grouped_observations.end()) continue;
      const auto ref_obs = group_obs->second.find(key.reference);
      if (ref_obs == group_obs->second.end()) continue;
      const StationObs& ref_station = key.signal == profile->first
                                          ? ref_obs->second.rover_l1 : ref_obs->second.rover_l2;
      const StationObs& base_ref_station = key.signal == profile->first
                                               ? ref_obs->second.base_l1 : ref_obs->second.base_l2;
      if (!ref_station.measurement || !base_ref_station.measurement ||
          !ref_station.geometry || !base_ref_station.geometry) continue;
      for (Eigen::Index row = 0; row < dd.residual_m.size(); ++row) {
        const auto& id = dd.rows[static_cast<std::size_t>(row)];
        if (id.group != *key.group || id.signal != key.signal || id.target == key.target) continue;
        const bool phase = id.carrier_phase;
        const double shared_reference_variance =
            compute_meas_variance(*ref_station.measurement, ref_station.geometry->elevation_rad,
                                  phase, wavelength, config_.model) +
            compute_meas_variance(*base_ref_station.measurement,
                                  base_ref_station.geometry->elevation_rad, phase,
                                  wavelength, config_.model);
        state_measurement_cross(state_col, row) =
            (phase ? 1.0 : -1.0) * shared_reference_variance / wavelength;
      }
    }

    // e=xhat-xtrue, C=Cov(e,v)。因此 S=H P H^T+R-H C-C^T H^T，
    // Cov(e,innovation)=P H^T-C；不能把本历元新弧的 Nhat 再当成独立先验。
    const detail::ObservationMatrix h = dd.jacobian.sparseView();
    const auto* cross = new_arc_keys.empty() ? nullptr : &state_measurement_cross;
    const auto innovation = detail::innovation(h, candidate.covariance, dd.covariance_m2, cross);
    const auto& innovation_covariance = innovation.covariance;
    Eigen::LLT<Eigen::MatrixXd> innovation_llt(innovation_covariance);
    if (innovation_llt.info() != Eigen::Success) break;
    const Eigen::MatrixXd gain = innovation_llt.solve(innovation.hp_minus_ct).transpose();
    nis = dd.residual_m.dot(innovation_llt.solve(dd.residual_m));
    nis_threshold = static_cast<double>(dd.residual_m.size()) +
                    5.0 * std::sqrt(2.0 * static_cast<double>(dd.residual_m.size()));

    if (std::isfinite(nis) && nis <= nis_threshold) {
      const Eigen::VectorXd correction = gain * dd.residual_m;
      posterior_x = candidate.x + correction;
      posterior_covariance = detail::joseph(h, candidate.covariance, dd.covariance_m2, gain, cross);
      if (!posterior_x.allFinite() || !posterior_covariance.allFinite() ||
          Eigen::LLT<Eigen::MatrixXd>(posterior_covariance).info() != Eigen::Success) break;
      update_ready = true;
      break;
    }

    if (retry == 3) break;
    std::map<models::DdGroupKey, std::map<core::SatelliteId, int>> flagged_targets;
    std::map<models::DdGroupKey, std::map<core::SatelliteId, double>> target_scores;
    std::map<models::DdGroupKey,
             std::map<std::tuple<core::SignalId, bool, bool>, std::set<core::SatelliteId>>>
        common_reference_signatures;
    const Eigen::VectorXd preliminary_correction = gain * dd.residual_m;
    const Eigen::VectorXd preliminary_postfit =
        dd.residual_m - dd.jacobian * preliminary_correction;
    const Eigen::MatrixXd residual_map =
        Eigen::MatrixXd::Identity(dd.residual_m.size(), dd.residual_m.size()) -
        h * gain;
    const auto postfit_variances = detail::projected_variances(residual_map, innovation_covariance);
    for (Eigen::Index row = 0; row < dd.residual_m.size(); ++row) {
      const double variance = postfit_variances(row);
      if (!(variance > 1e-12)) continue;
      const auto& id = dd.rows[static_cast<std::size_t>(row)];
      const double residual = std::abs(preliminary_postfit(row));
      const double normalized = residual / std::sqrt(variance);
      const double floor = id.carrier_phase ? 0.05 : 1.5;
      if (normalized > 5.0 && residual > floor) {
        ++flagged_targets[id.group][id.target];
        target_scores[id.group][id.target] =
            std::max(target_scores[id.group][id.target], normalized);
        common_reference_signatures[id.group]
            [std::make_tuple(id.signal, id.carrier_phase, preliminary_postfit(row) >= 0.0)]
                .insert(id.target);
        excluded_rows.push_back(id);
      }
    }
    if (flagged_targets.empty()) break;

    std::optional<std::pair<models::DdGroupKey, core::SatelliteId>> suspect;
    int group_flagged_targets = 0;
    double strongest_score = -1.0;
    for (const auto& [group, scores] : target_scores) {
      for (const auto& [satellite, score] : scores) {
        if (score > strongest_score) {
          strongest_score = score;
          suspect.emplace(group, satellite);
          group_flagged_targets = static_cast<int>(scores.size());
        }
      }
    }
    if (!suspect) break;
    const auto& [suspect_group, suspect_satellite] = *suspect;

    auto remove_group_target = [&](const models::DdGroupKey& group,
                                   core::SatelliteId satellite) {
      std::vector<AmbiguityKey> remove;
      for (const auto& key : candidate.layout.ambiguities) {
        if (ambiguity_in_group(key, group) && key.target == satellite) remove.push_back(key);
      }
      if (remove.empty() || candidate.layout.num_ambiguities() - static_cast<int>(remove.size()) < 6)
        return false;
      candidate = remove_ambiguities(candidate, remove);
      auto& targets = mature_targets[group];
      targets.erase(std::remove(targets.begin(), targets.end(), satellite), targets.end());
      new_arc_keys.erase(std::remove_if(new_arc_keys.begin(), new_arc_keys.end(),
          [&](const auto& key) { return key.group == group && key.target == satellite; }),
          new_arc_keys.end());
      new_targets.erase(std::remove_if(new_targets.begin(), new_targets.end(),
          [&](const auto& target) { return target.group == group && target.satellite == satellite; }),
          new_targets.end());
      if (std::none_of(new_targets.begin(), new_targets.end(),
          [&](const auto& target) { return target.group == group; })) {
        groups_with_new_arcs.erase(group);
      }
      return true;
    };

    // 同一组多个目标出现一致的异常，优先假设共享参考站观测有粗差：换到
    // 另一颗成熟星作参考，再删除旧参考星对应的弧；逐目标删除会把整组清空。
    if (group_flagged_targets > 1) {
      bool coherent_reference_signature = false;
      for (const auto& [signature, targets] : common_reference_signatures[suspect_group]) {
        (void)signature;
        if (targets.size() >= 2) coherent_reference_signature = true;
      }
      // 多个目标异常本身不足以证明参考星粗差。只有共享同一频点/观测型别、
      // 同一残差方向的异常行形成一致性证据时才尝试换基，否则事务保守回滚。
      if (!coherent_reference_signature) break;
      const auto current_ref = update_references.find(suspect_group);
      const auto qualified_it = qualified.find(suspect_group);
      bool rebased = false;
      if (current_ref != update_references.end() && qualified_it != qualified.end()) {
        for (const auto& replacement : qualified_it->second) {
          if (replacement == current_ref->second ||
              std::any_of(new_targets.begin(), new_targets.end(), [&](const auto& target) {
                return target.group == suspect_group && target.satellite == replacement;
              })) continue;
          quality::ReferenceDecision decision;
          decision.action = quality::ReferenceAction::Change;
          decision.previous = current_ref->second;
          decision.current = replacement;
          const auto transformed = check_quality
              ? transform_group_reference(candidate, suspect_group, decision,
                                          base_quality, rover_quality)
              : transform_group_reference(candidate, suspect_group, decision);
          if (!transformed.has_value()) continue;
          candidate = *transformed;
          const auto old_reference = *decision.previous;
          std::vector<AmbiguityKey> old_reference_keys;
          for (const auto& key : candidate.layout.ambiguities) {
            if (ambiguity_in_group(key, suspect_group) && key.target == old_reference)
              old_reference_keys.push_back(key);
          }
          candidate = remove_ambiguities(candidate, old_reference_keys);
          candidate = remove_ambiguities(candidate, [&] {
            std::vector<AmbiguityKey> discard_new;
            for (const auto& key : new_arc_keys) {
              if (key.group == suspect_group) discard_new.push_back(key);
            }
            return discard_new;
          }());
          new_arc_keys.erase(std::remove_if(new_arc_keys.begin(), new_arc_keys.end(),
              [&](const auto& key) { return key.group == suspect_group; }), new_arc_keys.end());
          new_targets.erase(std::remove_if(new_targets.begin(), new_targets.end(),
              [&](const auto& target) { return target.group == suspect_group; }), new_targets.end());
          groups_with_new_arcs.erase(suspect_group);
          update_references.insert_or_assign(suspect_group, replacement);
          locally_rebased_references.insert_or_assign(suspect_group, replacement);
          auto& targets = mature_targets[suspect_group];
          targets.clear();
          for (const auto& key : candidate.layout.ambiguities) {
            if (ambiguity_in_group(key, suspect_group) && key.target != replacement &&
                std::find(targets.begin(), targets.end(), key.target) == targets.end())
              targets.push_back(key.target);
          }
          rebased = true;
          break;
        }
      }
      if (rebased) continue;
      break;
    }

    if (!remove_group_target(suspect_group, suspect_satellite)) break;
  }

  if (!update_ready) {
    const bool quality_rejected = !insufficient_measurements && nis > nis_threshold;
    add_reason_unique(solution.reasons, insufficient_measurements ? Reason::InsufficientGeometry
        : (quality_rejected ? Reason::QualityRejected : Reason::NumericFailure));
    solution.filter_action = insufficient_measurements ? "insufficient_geometry"
        : (quality_rejected ? "rollback_quality_rejected" : "rollback");
    solution.nis = nis;
    solution.nis_threshold = nis_threshold;
    last_diag_.action = solution.filter_action;
    last_diag_.excluded_rows = excluded_rows;
    return solution;
  }

  if (config_.ambiguity.options.subset_mode == ambiguity::SubsetMode::Shadow) {
    solution.predicted_position_ecef_m = predicted->x.head<3>();
    // Elapsed GPST bounds the window even across skipped updates and rollbacks.
    if (config_.mode == engine::PositioningMode::Static && grouped_initialization_time_) {
      const double age_s = core::seconds_between(epoch_time, *grouped_initialization_time_);
      if (age_s > 0. && age_s <= std::min(300., 10. * pred_config_.sample_interval_s)) {
        solution.startup_prediction_covariance_m2 = predicted->covariance.topLeftCorner<3, 3>();
      }
    }
  }
  const Eigen::VectorXd correction = posterior_x - candidate.x;
  candidate.x = posterior_x;
  candidate.covariance = posterior_covariance;
  candidate.time = epoch_time;
  committed_ = candidate;
  grouped_ref_selector_ = candidate_selector;
  for (const auto& group : explicit_reference_groups) reference_overrides_.erase(group);
  for (const auto& [group, reference] : locally_rebased_references) {
    reference_overrides_.insert_or_assign(group, reference);
  }
  solution.status = SolutionStatus::Float;
  solution.position_ecef_m = candidate.x.head<3>();
  solution.position_covariance_m2 = candidate.covariance.topLeftCorner<3, 3>();
  if (candidate.layout.kinematic) solution.velocity_ecef_m_s = candidate.x.segment<3>(3);
  if (!update_references.empty()) solution.reference_satellite = update_references.begin()->second;
  solution.ambiguity_count = candidate.layout.num_ambiguities();
  solution.state_dimension = candidate.layout.size();
  solution.filter_action = !excluded_rows.empty()
                               ? "measurement_update_with_outlier_exclusion"
                               : (groups_with_new_arcs.empty()
                                      ? "measurement_update"
                                      : "measurement_update_with_new_arcs");
  solution.nis = nis;
  solution.nis_threshold = nis_threshold;
  solution.ephemeris_ids = dd.ephemeris_ids;
  fill_group_diagnostics(solution, candidate.layout, update_references);
  solution.fit.rows = static_cast<int>(dd.rows.size());
  solution.fit.dof = static_cast<int>(dd.rows.size());
  solution.fit.weighted_sse = nis;
  if (!dd.rows.empty()) solution.fit.variance_factor = nis / static_cast<double>(dd.rows.size());
  double code_sum = 0.0;
  double phase_sum = 0.0;
  std::size_t code_count = 0;
  std::size_t phase_count = 0;
  const Eigen::VectorXd posterior_residual = dd.residual_m - dd.jacobian * correction;
  for (std::size_t i = 0; i < dd.rows.size(); ++i) {
    const double squared = posterior_residual(static_cast<Eigen::Index>(i)) *
                           posterior_residual(static_cast<Eigen::Index>(i));
    if (dd.rows[i].carrier_phase) {
      phase_sum += squared;
      ++phase_count;
    } else {
      code_sum += squared;
      ++code_count;
    }
  }
  if (code_count != 0) solution.fit.code_rms_m = std::sqrt(code_sum / static_cast<double>(code_count));
  if (phase_count != 0) solution.fit.phase_rms_m = std::sqrt(phase_sum / static_cast<double>(phase_count));
  last_diag_.action = solution.filter_action;
  last_diag_.state_dim = static_cast<std::size_t>(candidate.layout.size());
  last_diag_.num_ambiguities = candidate.layout.ambiguities.size();
  last_diag_.nis = nis;
  last_diag_.nis_threshold = nis_threshold;
  last_diag_.measurement_dof = static_cast<int>(dd.rows.size());
  last_diag_.excluded_rows = excluded_rows;
  if (!update_references.empty()) last_diag_.reference_sat = update_references.begin()->second;
  return solution;
}

Solution FloatFilter::process(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality,
    const std::optional<quality::ReferenceDecision>& reference_decision,
    const core::Ecef& rover_seed) {
  Solution sol;
  sol.estimator = "gps_float_ekf";
  sol.state_model = config_.mode != engine::PositioningMode::Kinematic
                        ? "static_ekf"
                        : (config_.dynamic_position_model == engine::DynamicPositionModel::WhiteNoisePosition
                               ? "white_noise_position" : "velocity_ekf");
  sol.status = SolutionStatus::Invalid;

  if (!pair.rover) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return sol;
  }
  sol.time = pair.rover->time;
  sol.base_dt_s = static_cast<double>(pair.rover_minus_base_ns) * 1e-9;
  sol.wait_s = static_cast<double>(pair.waited_ns) * 1e-9;
  sol.navigation_policy =
      (config_.navigation_policy == engine::NavigationPolicy::Postprocess) ? "postprocess" : "forward";

  if (!pair.base) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return sol;
  }

  if (!config_.base_station.has_value() ||
      !config_.base_station->arp_ecef_m.allFinite() ||
      config_.base_station->arp_ecef_m.norm() <= 1000.0) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return sol;
  }
  const core::Ecef base_pos = config_.base_station->arp_ecef_m;
  const std::string& base_coord_id = config_.base_station->coordinate_id;
  sol.base_coordinate_id = base_coord_id;

  if (config_.uses_grouped_solver() ||
      config_.residual_atmosphere == "iono_estimated" ||
      config_.dynamic_position_model == engine::DynamicPositionModel::WhiteNoisePosition) {
    core::Ecef seed = rover_seed;
    if (committed_.has_value()) seed = committed_->x.head<3>();
    const auto prepared = solve_grouped_float_wls(pair, store, config_, seed);
    Solution result = process_grouped(
        prepared.geometry_rows, pair.rover->time, base_pos, base_quality,
        rover_quality, std::nullopt, rover_seed, base_coord_id);
    result.base_dt_s = sol.base_dt_s;
    result.wait_s = sol.wait_s;
    result.navigation_policy = sol.navigation_policy;
    return result;
  }

  // 提取 GPS L1/L2
  std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                        std::optional<decode::SignalMeasurement>>>
      base_gps;
  for (const auto& sig : pair.base->signals) {
    if (sig.satellite.constellation() != core::Constellation::GPS) continue;
    auto& p = base_gps[sig.satellite];
    if (sig.signal.band() == core::FrequencyBand::L1 &&
        sig.signal.tracking_code() == core::TrackingCode::CA) {
      p.first = sig;
    } else if (sig.signal.band() == core::FrequencyBand::L2 &&
               sig.signal.tracking_code() == core::TrackingCode::W) {
      p.second = sig;
    }
  }

  std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                        std::optional<decode::SignalMeasurement>>>
      rover_gps;
  for (const auto& sig : pair.rover->signals) {
    if (sig.satellite.constellation() != core::Constellation::GPS) continue;
    auto& p = rover_gps[sig.satellite];
    if (sig.signal.band() == core::FrequencyBand::L1 &&
        sig.signal.tracking_code() == core::TrackingCode::CA) {
      p.first = sig;
    } else if (sig.signal.band() == core::FrequencyBand::L2 &&
               sig.signal.tracking_code() == core::TrackingCode::W) {
      p.second = sig;
    }
  }

  const auto available_before =
      (config_.navigation_policy == engine::NavigationPolicy::Postprocess)
          ? core::GnssTime::from_gps_week(4000, 0)
          : pair.rover->time;

  std::vector<PairCandidate> common_candidates;
  for (const auto& [sat, r_pair] : rover_gps) {
    const auto b_it = base_gps.find(sat);
    if (b_it == base_gps.end()) continue;

    const auto& b_pair = b_it->second;
    const auto& b_m1 = b_pair.first;
    const auto& b_m2 = b_pair.second;
    const auto& r_m1 = r_pair.first;
    const auto& r_m2 = r_pair.second;

    if (!b_m1.has_value() || !b_m2.has_value() ||
        !r_m1.has_value() || !r_m2.has_value() ||
        !b_m1->pseudorange_m.has_value() || !b_m2->pseudorange_m.has_value() ||
        !r_m1->pseudorange_m.has_value() || !r_m2->pseudorange_m.has_value() ||
        !b_m1->phase_cycles.has_value() || !b_m2->phase_cycles.has_value() ||
        !r_m1->phase_cycles.has_value() || !r_m2->phase_cycles.has_value()) {
      continue;
    }

    if (*b_m1->pseudorange_m <= 0.0 || *b_m2->pseudorange_m <= 0.0 ||
        *r_m1->pseudorange_m <= 0.0 || *r_m2->pseudorange_m <= 0.0) {
      continue;
    }

    const double tau_b_s = *b_m1->pseudorange_m / models::kSpeedOfLight;
    const auto tx_b = core::GnssTime(
        pair.base->time.seconds(),
        pair.base->time.nanoseconds() - static_cast<std::int64_t>(tau_b_s * 1e9));

    const double tau_r_s = *r_m1->pseudorange_m / models::kSpeedOfLight;
    const auto tx_r = core::GnssTime(
        pair.rover->time.seconds(),
        pair.rover->time.nanoseconds() - static_cast<std::int64_t>(tau_r_s * 1e9));

    const auto sel = store.select_common(
        sat, r_m1->signal, tx_b, tx_r, available_before,
        std::min(pair.base->navigation_cutoff_sequence,
                 pair.rover->navigation_cutoff_sequence));
    if (sel.status != navigation::SelectionStatus::Selected || !sel.ephemeris) {
      continue;
    }

    common_candidates.push_back({sat, sel.ephemeris, *b_m1, *b_m2, *r_m1, *r_m2});
  }

  if (common_candidates.size() < 4) {
    add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
    return sol;
  }

  // 构造几何观测行
  std::vector<models::StationSignalRow> geometry_rows;
  const decode::StationId st_base{decode::StationRole::Base, "base"};
  const decode::StationId st_rover{decode::StationRole::Rover, "rover"};

  // 若滤波器已有提交解，使用提交解的位置作为展开初值；否则使用 rover_seed
  core::Ecef linearization_seed = rover_seed;
  if (committed_.has_value()) {
    linearization_seed = committed_->x.head<3>();
  }

  for (const auto& cand : common_candidates) {
    auto b_row = models::build_code_row(
        *cand.eph, pair.base->time, cand.base_m1, cand.base_m2, base_pos, config_.model);
    if (!b_row.has_value()) continue;

    auto r_row = models::build_code_row(
        *cand.eph, pair.rover->time, cand.rover_m1, cand.rover_m2, linearization_seed, config_.model);
    if (!r_row.has_value()) continue;

    const double tgd = cand.eph->tgd1_s.value_or(0.0);
    geometry_rows.emplace_back(st_base, cand.base_m1, b_row->geometry, tgd);
    geometry_rows.emplace_back(st_base, cand.base_m2, b_row->geometry, tgd);
    geometry_rows.emplace_back(st_rover, cand.rover_m1, r_row->geometry, tgd);
    geometry_rows.emplace_back(st_rover, cand.rover_m2, r_row->geometry, tgd);
  }

  Solution result = process(
      geometry_rows, pair.rover->time, base_pos, base_quality,
      rover_quality, reference_decision, rover_seed, base_coord_id);

  result.base_dt_s = sol.base_dt_s;
  result.wait_s = sol.wait_s;
  result.navigation_policy = sol.navigation_policy;
  return result;
}

Solution FloatFilter::process(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality,
    const std::optional<quality::ReferenceDecision>& reference_decision,
    const core::Ecef& rover_seed,
    const std::string& base_coord_id) {
  if (config_.uses_grouped_solver() ||
      config_.residual_atmosphere == "iono_estimated" ||
      config_.dynamic_position_model == engine::DynamicPositionModel::WhiteNoisePosition) {
    std::optional<quality::GroupReferenceDecisions> grouped;
    if (reference_decision.has_value()) {
      const auto profile = models::dual_profile(core::Constellation::GPS);
      if (profile.has_value()) {
        quality::GroupReferenceDecisions decisions;
        decisions.emplace(models::DdGroupKey{core::Constellation::GPS, profile->first,
                                              profile->second, "gps_1c2w"},
                          *reference_decision);
        grouped = std::move(decisions);
      }
    }
    return process_grouped(geometry_rows, epoch_time, base_pos, base_quality,
                           rover_quality, grouped, rover_seed, base_coord_id);
  }
  last_diag_ = FilterStepDiagnostics{};
  last_geometry_rows_ = geometry_rows;
  Solution sol;
  sol.time = epoch_time;
  sol.estimator = "gps_float_ekf";
  sol.state_model = config_.mode == engine::PositioningMode::Kinematic
                        ? "velocity_ekf" : "static_ekf";
  sol.status = SolutionStatus::Invalid;
  sol.base_coordinate_id = base_coord_id;

  // 1. 验证基站与种子
  if (!base_pos.allFinite() || base_pos.norm() <= 1000.0) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return sol;
  }
  if (!rover_seed.allFinite() || rover_seed.norm() <= 1000.0) {
    if (!committed_.has_value()) {
      add_reason_unique(sol.reasons, Reason::SeedMissing);
      return sol;
    }
  }

  // 检查历元时间顺序
  if (has_seen_epoch_ && !(last_seen_time_ < epoch_time)) {
    add_reason_unique(sol.reasons, Reason::LateEpoch);
    return sol;
  }
  last_seen_time_ = epoch_time;
  has_seen_epoch_ = true;

  // 非有限观测不能进入新弧初值（该分支不经过测量更新的数值检查）。
  for (const auto& row : geometry_rows) {
    const auto& m = row.measurement;
    if ((m.phase_cycles && !std::isfinite(*m.phase_cycles)) ||
        (m.pseudorange_m && !std::isfinite(*m.pseudorange_m))) {
      add_reason_unique(sol.reasons, Reason::NumericFailure);
      sol.filter_action = "rollback";
      last_diag_.action = "rollback_numeric_failure";
      return sol;
    }
  }

  // 2. 提取双频合格卫星集合
  const auto sat_obs = extract_sat_obs(geometry_rows);
  const double min_el_rad = config_.model.elevation_deg * (kPi / 180.0);
  std::vector<core::SatelliteId> qualified_sats;
  for (const auto& [sat, obs] : sat_obs) {
    if (!obs.has_full_dual_freq()) continue;
    // 一旦调用方提供质量记录，四条弧必须全部有效；缺记录不能视作通过。
    if (!base_quality.records.empty() || !rover_quality.records.empty()) {
      const auto l1 = obs.base_l1.measurement->signal;
      const auto l2 = obs.base_l2.measurement->signal;
      if (!base_quality.has_valid_phase(sat, l1) || !base_quality.has_valid_phase(sat, l2) ||
          !rover_quality.has_valid_phase(sat, l1) || !rover_quality.has_valid_phase(sat, l2)) continue;
    }
    const double el_b = std::min(obs.base_l1.geometry->elevation_rad, obs.base_l2.geometry->elevation_rad);
    const double el_r = std::min(obs.rover_l1.geometry->elevation_rad, obs.rover_l2.geometry->elevation_rad);
    if (std::min(el_b, el_r) < min_el_rad) continue;
    qualified_sats.push_back(sat);
  }

  if (qualified_sats.size() < 4) {
    add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
    return sol;
  }

  // 3. 确定参考星决策
  auto candidate_selector = ref_selector_;
  quality::ReferenceDecision decision;
  if (reference_decision.has_value()) {
    decision = *reference_decision;
  } else {
    auto sel_opt = candidate_selector.select(base_quality, rover_quality, geometry_rows);
    if (!sel_opt.has_value()) {
      add_reason_unique(sol.reasons, Reason::QualityRejected);
      return sol;
    }
    decision = *sel_opt;
  }

  if (!decision.current.has_value()) {
    if (decision.action == quality::ReferenceAction::ResetGroup) {
      reset("no_qualified_reference");
    }
    add_reason_unique(sol.reasons, Reason::QualityRejected);
    return sol;
  }
  if (std::find(qualified_sats.begin(), qualified_sats.end(), *decision.current) == qualified_sats.end()) {
    add_reason_unique(sol.reasons, Reason::QualityRejected);
    return sol;
  }
  std::vector<models::StationSignalRow> qualified_rows;
  for (const auto& row : geometry_rows) {
    if (std::find(qualified_sats.begin(), qualified_sats.end(), row.measurement.satellite) != qualified_sats.end()) {
      qualified_rows.push_back(row);
    }
  }

  // 4. 初始化分支 (未初始化或 ResetGroup)
  if (!committed_.has_value() || decision.action == quality::ReferenceAction::ResetGroup) {
    if (decision.action == quality::ReferenceAction::ResetGroup) {
      reset("reference_reset_group");
    }

    auto wls_res = solve_float_wls(
        qualified_rows, epoch_time, base_pos, rover_seed,
        config_.model, decision.current, base_coord_id);

    if (wls_res.solution.status != SolutionStatus::Float || !wls_res.state.has_value()) {
      sol.reasons = wls_res.solution.reasons;
      return sol;
    }
    if (!initialization_quality_passes(config_, wls_res.solution)) {
      add_reason_unique(sol.reasons, Reason::QualityRejected);
      sol.filter_action = "rollback_initialization_quality";
      return sol;
    }

    FloatState init_state;
    if (config_.mode == engine::PositioningMode::Kinematic) {
      init_state.time = epoch_time;
      init_state.layout = wls_res.state->layout;
      init_state.layout.kinematic = true;

      const int num_amb = init_state.layout.num_ambiguities();
      const int dim = 6 + num_amb;
      init_state.x = Eigen::VectorXd::Zero(dim);
      init_state.x.head<3>() = wls_res.state->x.head<3>();
      init_state.x.segment<3>(3).setZero();
      init_state.x.tail(num_amb) = wls_res.state->x.tail(num_amb);

      init_state.covariance = Eigen::MatrixXd::Zero(dim, dim);
      init_state.covariance.topLeftCorner<3, 3>() =
          wls_res.state->covariance.topLeftCorner<3, 3>();
      init_state.covariance.block<3, 3>(3, 3) =
          Eigen::Matrix3d::Identity() * 900.0;  // 30 m/s 速度先验方差
      init_state.covariance.block(0, 6, 3, num_amb) =
          wls_res.state->covariance.block(0, 3, 3, num_amb);
      init_state.covariance.block(6, 0, num_amb, 3) =
          wls_res.state->covariance.block(3, 0, num_amb, 3);
      init_state.covariance.bottomRightCorner(num_amb, num_amb) =
          wls_res.state->covariance.bottomRightCorner(num_amb, num_amb);
    } else {
      init_state = *wls_res.state;
    }

    // 匹配真实弧 ID
    for (auto& amb : init_state.layout.ambiguities) {
      if (auto aid = base_quality.get_arc_id(amb.target, amb.signal)) amb.target_base = *aid;
      if (auto aid = rover_quality.get_arc_id(amb.target, amb.signal)) amb.target_rover = *aid;
      if (auto aid = base_quality.get_arc_id(amb.reference, amb.signal)) amb.reference_base = *aid;
      if (auto aid = rover_quality.get_arc_id(amb.reference, amb.signal)) amb.reference_rover = *aid;
    }

    committed_ = init_state;
    ref_selector_ = candidate_selector;

    last_diag_.action = "initialize_wls";
    last_diag_.state_dim = static_cast<std::size_t>(committed_->x.size());
    last_diag_.num_ambiguities = committed_->layout.ambiguities.size();
    last_diag_.reference_sat = decision.current;
    last_diag_.code_rms_m = wls_res.solution.fit.code_rms_m.value_or(0.0);
    last_diag_.phase_rms_m = wls_res.solution.fit.phase_rms_m.value_or(0.0);
    last_diag_.measurement_dof = wls_res.solution.fit.dof;

    sol = wls_res.solution;
    sol.estimator = "gps_float_ekf";
    if (committed_->layout.kinematic) sol.velocity_ecef_m_s = committed_->x.segment<3>(3);
    sol.filter_action = "initialize_wls";
    sol.state_dimension = static_cast<int>(committed_->x.size());
    return sol;
  }

  // 5. 时间更新与先验预测
  const double dt_s = core::seconds_between(epoch_time, committed_->time);
  if (dt_s <= 0.0) {
    add_reason_unique(sol.reasons, Reason::LateEpoch);
    return sol;
  }

  if (dt_s > pred_config_.reset_gap_s) {
    reset("gap_exceeded");
    return process(geometry_rows, epoch_time, base_pos, base_quality,
                   rover_quality, reference_decision, rover_seed, base_coord_id);
  }

  auto pred_opt = predict(*committed_, epoch_time, pred_config_);
  if (!pred_opt.has_value()) {
    reset("predict_failed");
    return process(geometry_rows, epoch_time, base_pos, base_quality,
                   rover_quality, reference_decision, rover_seed, base_coord_id);
  }
  FloatState candidate = *pred_opt;

  // 6. 参考星变更处理
  if (decision.action == quality::ReferenceAction::Change) {
    std::optional<FloatState> trans_opt;
    if (!base_quality.records.empty() || !rover_quality.records.empty()) {
      trans_opt = transform_reference(candidate, decision, base_quality, rover_quality);
    } else {
      trans_opt = transform_reference(candidate, decision);
    }

    if (!trans_opt.has_value()) {
      reset("reference_transform_failed");
      return process(geometry_rows, epoch_time, base_pos, base_quality,
                     rover_quality, reference_decision, rover_seed, base_coord_id);
    }
    candidate = *trans_opt;
  }

  // 7. 失效/失锁弧清理
  std::vector<AmbiguityKey> keys_to_remove;
  const core::SatelliteId current_ref = *decision.current;
  for (const auto& amb : candidate.layout.ambiguities) {
    // 检查卫星是否依然在合格集合中
    if (std::find(qualified_sats.begin(), qualified_sats.end(), amb.target) == qualified_sats.end()) {
      keys_to_remove.push_back(amb);
      continue;
    }
    // 若有质量弧追踪，核查 4 条观测弧连续性
    if (!base_quality.records.empty() || !rover_quality.records.empty()) {
      bool ok = true;
      if (const auto* rec = base_quality.find(amb.target, amb.signal)) {
        if ((rec->status != quality::ArcStatus::Continuous && rec->status != quality::ArcStatus::NewArc) ||
            !rec->is_valid || !rec->arc_id.has_value() || *rec->arc_id != amb.target_base) {
          ok = false;
        }
      }
      if (const auto* rec = rover_quality.find(amb.target, amb.signal)) {
        if ((rec->status != quality::ArcStatus::Continuous && rec->status != quality::ArcStatus::NewArc) ||
            !rec->is_valid || !rec->arc_id.has_value() || *rec->arc_id != amb.target_rover) {
          ok = false;
        }
      }
      if (const auto* rec = base_quality.find(amb.reference, amb.signal)) {
        if ((rec->status != quality::ArcStatus::Continuous && rec->status != quality::ArcStatus::NewArc) ||
            !rec->is_valid || !rec->arc_id.has_value() || *rec->arc_id != amb.reference_base) {
          ok = false;
        }
      }
      if (const auto* rec = rover_quality.find(amb.reference, amb.signal)) {
        if ((rec->status != quality::ArcStatus::Continuous && rec->status != quality::ArcStatus::NewArc) ||
            !rec->is_valid || !rec->arc_id.has_value() || *rec->arc_id != amb.reference_rover) {
          ok = false;
        }
      }
      if (!ok) {
        keys_to_remove.push_back(amb);
      }
    }
  }

  if (!keys_to_remove.empty()) {
    // 当前增广以双频卫星为单位；单频换弧时同步移除另一频，避免重复键。
    std::set<core::SatelliteId> removed_targets;
    for (const auto& key : keys_to_remove) removed_targets.insert(key.target);
    keys_to_remove.clear();
    for (const auto& key : candidate.layout.ambiguities) {
      if (removed_targets.count(key.target)) keys_to_remove.push_back(key);
    }
    candidate = remove_ambiguities(candidate, keys_to_remove);
  }

  // 8. 检查新卫星并执行严密增广与全历元隔离
  const core::SignalId sig_l1(core::Constellation::GPS, core::FrequencyBand::L1, core::TrackingCode::CA);
  const core::SignalId sig_l2(core::Constellation::GPS, core::FrequencyBand::L2, core::TrackingCode::W);

  std::vector<core::SatelliteId> new_targets;
  for (const auto& sat : qualified_sats) {
    if (sat == current_ref) continue;
    if (!candidate.layout.contains_target(sat, sig_l1) ||
        !candidate.layout.contains_target(sat, sig_l2)) {
      new_targets.push_back(sat);
    }
  }

  if (!new_targets.empty()) {
    // 存在新卫星，计算 a_new 与全协方差
    const auto ref_obs_it = sat_obs.find(current_ref);
    if (ref_obs_it == sat_obs.end() || !ref_obs_it->second.has_full_dual_freq()) {
      add_reason_unique(sol.reasons, Reason::QualityRejected);
      return sol;
    }
    const auto& ref_obs = ref_obs_it->second;

    const std::size_t k_new = new_targets.size();
    const std::size_t num_new_amb = 2 * k_new;

    Eigen::VectorXd a_new = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_new_amb));
    Eigen::MatrixXd cov_new = Eigen::MatrixXd::Zero(
        static_cast<Eigen::Index>(num_new_amb), static_cast<Eigen::Index>(num_new_amb));

    std::vector<AmbiguityKey> new_keys;
    new_keys.reserve(num_new_amb);

    // 参考星方差
    const double u_ref_p1 = compute_meas_variance(*ref_obs.rover_l1.measurement, ref_obs.rover_l1.geometry->elevation_rad, false, models::kGpsLambda1M, config_.model) +
                            compute_meas_variance(*ref_obs.base_l1.measurement, ref_obs.base_l1.geometry->elevation_rad, false, models::kGpsLambda1M, config_.model);
    const double u_ref_p2 = compute_meas_variance(*ref_obs.rover_l2.measurement, ref_obs.rover_l2.geometry->elevation_rad, false, models::kGpsLambda2M, config_.model) +
                            compute_meas_variance(*ref_obs.base_l2.measurement, ref_obs.base_l2.geometry->elevation_rad, false, models::kGpsLambda2M, config_.model);
    const double u_ref_l1 = compute_meas_variance(*ref_obs.rover_l1.measurement, ref_obs.rover_l1.geometry->elevation_rad, true, models::kGpsLambda1M, config_.model) +
                            compute_meas_variance(*ref_obs.base_l1.measurement, ref_obs.base_l1.geometry->elevation_rad, true, models::kGpsLambda1M, config_.model);
    const double u_ref_l2 = compute_meas_variance(*ref_obs.rover_l2.measurement, ref_obs.rover_l2.geometry->elevation_rad, true, models::kGpsLambda2M, config_.model) +
                            compute_meas_variance(*ref_obs.base_l2.measurement, ref_obs.base_l2.geometry->elevation_rad, true, models::kGpsLambda2M, config_.model);

    std::vector<double> u_tgt_p1(k_new), u_tgt_p2(k_new), u_tgt_l1(k_new), u_tgt_l2(k_new);

    for (std::size_t i = 0; i < k_new; ++i) {
      const auto& sat = new_targets[i];
      const auto& obs = sat_obs.at(sat);

      // a = (phi_r - phi_b - phi_r_q + phi_b_q) - (P_r - P_b - P_r_q + P_b_q)/lambda
      const double dd_phi1 = (*obs.rover_l1.measurement->phase_cycles - *obs.base_l1.measurement->phase_cycles) -
                             (*ref_obs.rover_l1.measurement->phase_cycles - *ref_obs.base_l1.measurement->phase_cycles);
      const double dd_p1_m = (*obs.rover_l1.measurement->pseudorange_m - *obs.base_l1.measurement->pseudorange_m) -
                             (*ref_obs.rover_l1.measurement->pseudorange_m - *ref_obs.base_l1.measurement->pseudorange_m);
      const double a1 = dd_phi1 - dd_p1_m / models::kGpsLambda1M;

      const double dd_phi2 = (*obs.rover_l2.measurement->phase_cycles - *obs.base_l2.measurement->phase_cycles) -
                             (*ref_obs.rover_l2.measurement->phase_cycles - *ref_obs.base_l2.measurement->phase_cycles);
      const double dd_p2_m = (*obs.rover_l2.measurement->pseudorange_m - *obs.base_l2.measurement->pseudorange_m) -
                             (*ref_obs.rover_l2.measurement->pseudorange_m - *ref_obs.base_l2.measurement->pseudorange_m);
      const double a2 = dd_phi2 - dd_p2_m / models::kGpsLambda2M;

      a_new(static_cast<Eigen::Index>(2 * i)) = a1;
      a_new(static_cast<Eigen::Index>(2 * i + 1)) = a2;

      decode::ArcId arc_tb1{decode::StationId{decode::StationRole::Base, "base"}, sat, sig_l1, 1};
      decode::ArcId arc_tr1{decode::StationId{decode::StationRole::Rover, "rover"}, sat, sig_l1, 1};
      decode::ArcId arc_qb1{decode::StationId{decode::StationRole::Base, "base"}, current_ref, sig_l1, 1};
      decode::ArcId arc_qr1{decode::StationId{decode::StationRole::Rover, "rover"}, current_ref, sig_l1, 1};

      decode::ArcId arc_tb2{decode::StationId{decode::StationRole::Base, "base"}, sat, sig_l2, 1};
      decode::ArcId arc_tr2{decode::StationId{decode::StationRole::Rover, "rover"}, sat, sig_l2, 1};
      decode::ArcId arc_qb2{decode::StationId{decode::StationRole::Base, "base"}, current_ref, sig_l2, 1};
      decode::ArcId arc_qr2{decode::StationId{decode::StationRole::Rover, "rover"}, current_ref, sig_l2, 1};

      if (auto aid = base_quality.get_arc_id(sat, sig_l1)) arc_tb1 = *aid;
      if (auto aid = rover_quality.get_arc_id(sat, sig_l1)) arc_tr1 = *aid;
      if (auto aid = base_quality.get_arc_id(current_ref, sig_l1)) arc_qb1 = *aid;
      if (auto aid = rover_quality.get_arc_id(current_ref, sig_l1)) arc_qr1 = *aid;

      if (auto aid = base_quality.get_arc_id(sat, sig_l2)) arc_tb2 = *aid;
      if (auto aid = rover_quality.get_arc_id(sat, sig_l2)) arc_tr2 = *aid;
      if (auto aid = base_quality.get_arc_id(current_ref, sig_l2)) arc_qb2 = *aid;
      if (auto aid = rover_quality.get_arc_id(current_ref, sig_l2)) arc_qr2 = *aid;

      const auto prof = *models::dual_profile(core::Constellation::GPS);
      const models::DdGroupKey gps_group{core::Constellation::GPS, prof.first, prof.second, "gps_1c2w"};
      new_keys.push_back(AmbiguityKey{sig_l1, sat, current_ref, arc_tb1, arc_tr1, arc_qb1, arc_qr1, "gps_1c", gps_group});
      new_keys.push_back(AmbiguityKey{sig_l2, sat, current_ref, arc_tb2, arc_tr2, arc_qb2, arc_qr2, "gps_2w", gps_group});

      u_tgt_p1[i] = compute_meas_variance(*obs.rover_l1.measurement, obs.rover_l1.geometry->elevation_rad, false, models::kGpsLambda1M, config_.model) +
                    compute_meas_variance(*obs.base_l1.measurement, obs.base_l1.geometry->elevation_rad, false, models::kGpsLambda1M, config_.model);
      u_tgt_p2[i] = compute_meas_variance(*obs.rover_l2.measurement, obs.rover_l2.geometry->elevation_rad, false, models::kGpsLambda2M, config_.model) +
                    compute_meas_variance(*obs.base_l2.measurement, obs.base_l2.geometry->elevation_rad, false, models::kGpsLambda2M, config_.model);
      u_tgt_l1[i] = compute_meas_variance(*obs.rover_l1.measurement, obs.rover_l1.geometry->elevation_rad, true, models::kGpsLambda1M, config_.model) +
                    compute_meas_variance(*obs.base_l1.measurement, obs.base_l1.geometry->elevation_rad, true, models::kGpsLambda1M, config_.model);
      u_tgt_l2[i] = compute_meas_variance(*obs.rover_l2.measurement, obs.rover_l2.geometry->elevation_rad, true, models::kGpsLambda2M, config_.model) +
                    compute_meas_variance(*obs.base_l2.measurement, obs.base_l2.geometry->elevation_rad, true, models::kGpsLambda2M, config_.model);
    }

    // 填充协方差
    for (std::size_t i = 0; i < k_new; ++i) {
      for (std::size_t j = 0; j < k_new; ++j) {
        const auto idx_l1_i = static_cast<Eigen::Index>(2 * i);
        const auto idx_l1_j = static_cast<Eigen::Index>(2 * j);
        const auto idx_l2_i = static_cast<Eigen::Index>(2 * i + 1);
        const auto idx_l2_j = static_cast<Eigen::Index>(2 * j + 1);

        if (i == j) {
          cov_new(idx_l1_i, idx_l1_j) = (u_ref_l1 + u_tgt_l1[i] + u_ref_p1 + u_tgt_p1[i]) /
                                        (models::kGpsLambda1M * models::kGpsLambda1M);
          cov_new(idx_l2_i, idx_l2_j) = (u_ref_l2 + u_tgt_l2[i] + u_ref_p2 + u_tgt_p2[i]) /
                                        (models::kGpsLambda2M * models::kGpsLambda2M);
        } else {
          cov_new(idx_l1_i, idx_l1_j) = (u_ref_l1 + u_ref_p1) /
                                        (models::kGpsLambda1M * models::kGpsLambda1M);
          cov_new(idx_l2_i, idx_l2_j) = (u_ref_l2 + u_ref_p2) /
                                        (models::kGpsLambda2M * models::kGpsLambda2M);
        }
      }
    }

    // 增广候选状态。
    const int old_dim = candidate.layout.size();
    const int aug_dim = old_dim + static_cast<int>(num_new_amb);

    Eigen::VectorXd x_aug = Eigen::VectorXd::Zero(aug_dim);
    x_aug.head(old_dim) = candidate.x;
    x_aug.tail(static_cast<Eigen::Index>(num_new_amb)) = a_new;

    Eigen::MatrixXd cov_aug = Eigen::MatrixXd::Zero(aug_dim, aug_dim);
    cov_aug.topLeftCorner(old_dim, old_dim) = candidate.covariance;
    cov_aug.bottomRightCorner(static_cast<Eigen::Index>(num_new_amb),
                              static_cast<Eigen::Index>(num_new_amb)) = cov_new;

    candidate.layout.ambiguities.insert(
        candidate.layout.ambiguities.end(), new_keys.begin(), new_keys.end());
    const auto prof = *models::dual_profile(core::Constellation::GPS);
    const models::DdGroupKey gps_group{core::Constellation::GPS, prof.first, prof.second, "gps_1c2w"};
    if (std::find(candidate.layout.groups.begin(), candidate.layout.groups.end(), gps_group) ==
        candidate.layout.groups.end()) {
      candidate.layout.groups.push_back(gps_group);
      std::sort(candidate.layout.groups.begin(), candidate.layout.groups.end());
    }
    candidate.x = x_aug;
    candidate.covariance = cov_aug;
    candidate.time = epoch_time;

    Eigen::LLT<Eigen::MatrixXd> augmentation_llt(candidate.covariance);
    if (!candidate.x.allFinite() || !candidate.covariance.allFinite() ||
        augmentation_llt.info() != Eigen::Success) {
      add_reason_unique(sol.reasons, Reason::NumericFailure);
      sol.filter_action = "rollback";
      last_diag_.action = "rollback_numeric_failure";
      return sol;
    }

    // 新模糊度由本历元 DD(P,L) 初始化；同一观测不能再作为独立 EKF 量测。
    // 单 GPS 兼容路径没有其它独立分组可更新，安全地提交初始化状态并等待下一历元。
    committed_ = candidate;
    ref_selector_ = candidate_selector;
    sol.status = SolutionStatus::Float;
    sol.filter_action = "augment_new_arcs";
    sol.predicted_position_ecef_m = candidate.x.head<3>();
    sol.position_ecef_m = candidate.x.head<3>();
    sol.position_covariance_m2 = candidate.covariance.topLeftCorner<3, 3>();
    sol.reference_satellite = current_ref;
    sol.ambiguity_count = candidate.layout.num_ambiguities();
    sol.state_dimension = static_cast<int>(candidate.x.size());

    last_diag_.action = "augment_new_arcs";
    last_diag_.state_dim = static_cast<std::size_t>(candidate.x.size());
    last_diag_.num_ambiguities = candidate.layout.ambiguities.size();
    last_diag_.reference_sat = current_ref;
    return sol;
  }

  // 9. 正常 EKF 测量更新
  if (candidate.layout.num_ambiguities() < 6) {  // 至少 3 目标星 * 2 频
    add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
    sol.status = SolutionStatus::Invalid;
    sol.predicted_position_ecef_m = candidate.x.head<3>();
    sol.position_ecef_m = candidate.x.head<3>();
    sol.position_covariance_m2 = candidate.covariance.topLeftCorner<3, 3>();
    sol.filter_action = "insufficient_geometry";
    return sol;
  }

  std::vector<models::StationSignalRow> current_rows = qualified_rows;
  std::vector<models::DdRowId> excluded_rows;

  // 最多 3 次粗差排除重试
  bool update_success = false;
  Eigen::VectorXd final_x_post;
  Eigen::MatrixXd final_P_post;
  double final_nis = 0.0;
  double final_nis_thresh = 0.0;
  double final_code_rms = 0.0;
  double final_phase_rms = 0.0;
  int final_m = 0;
  std::vector<std::string> final_ephemeris_ids;

  for (int retry = 0; retry <= 3; ++retry) {
    const core::Ecef rover_pos = candidate.x.head<3>();
    models::DdSystem dd;
    try {
      dd = models::build_double_difference(
          current_rows, candidate.layout, rover_pos, base_pos,
          &candidate.x, config_.model, current_ref);
    } catch (const std::exception&) {
      break;
    }

    const auto m = dd.residual_m.size();
    if (m < 12) {  // 3 目标星 * 4 行
      break;
    }

    const Eigen::MatrixXd& H = dd.jacobian;
    const Eigen::MatrixXd& R = dd.covariance_m2;

    // S = H P H^T + R
    const detail::ObservationMatrix sparse_h = H.sparseView();
    const auto innovation = detail::innovation(sparse_h, candidate.covariance, R);
    const auto& S = innovation.covariance;

    Eigen::LLT<Eigen::MatrixXd> llt_S(S);
    if (llt_S.info() != Eigen::Success) {
      break;
    }

    // K^T = S^{-1} (H P)
    const Eigen::MatrixXd K = llt_S.solve(innovation.hp_minus_ct).transpose();

    // NIS 检验
    const Eigen::VectorXd S_inv_nu = llt_S.solve(dd.residual_m);
    const double nis = dd.residual_m.dot(S_inv_nu);
    const double nis_thresh = static_cast<double>(m) + 5.0 * std::sqrt(2.0 * static_cast<double>(m));

    // 状态与 Joseph 协方差更新
    const Eigen::VectorXd x_post = candidate.x + K * dd.residual_m;
    Eigen::MatrixXd P_post = detail::joseph(sparse_h, candidate.covariance, R, K);

    // 数值与正定性校验
    if (!x_post.allFinite() || !P_post.allFinite() || x_post.head<3>().norm() <= 1000.0) {
      break;
    }
    Eigen::LLT<Eigen::MatrixXd> llt_P(P_post);
    if (llt_P.info() != Eigen::Success) {
      break;
    }

    // 后验残差 v = nu - H * (x_post - x_prior)
    const Eigen::VectorXd v = dd.residual_m - H * (x_post - candidate.x);

    // 计算分离 RMS
    const auto d = static_cast<std::size_t>(m / 4);
    double code_sse = 0.0;
    for (std::size_t i = 0; i < 2 * d; ++i) {
      const double r = v(static_cast<Eigen::Index>(i));
      code_sse += r * r;
    }
    const double code_rms = std::sqrt(code_sse / static_cast<double>(2 * d));

    double phase_sse = 0.0;
    for (std::size_t i = 2 * d; i < 4 * d; ++i) {
      const double r = v(static_cast<Eigen::Index>(i));
      phase_sse += r * r;
    }
    const double phase_rms = std::sqrt(phase_sse / static_cast<double>(2 * d));

    // 粗差筛查：检查归一化残差
    // Q_v = R - H * P_post * H^T
    const Eigen::VectorXd Q_v = R.diagonal() - detail::projected_variances(H, P_post);
    double max_norm_res = 0.0;
    Eigen::Index worst_row = -1;

    for (Eigen::Index i = 0; i < m; ++i) {
      const double var_v = Q_v(i);
      if (var_v > 1e-12) {
        const double norm_res = std::abs(v(i)) / std::sqrt(var_v);
        const bool is_phase_row = (i >= static_cast<Eigen::Index>(2 * d));
        const double min_abs_err = is_phase_row ? 0.05 : 1.5;
        if (norm_res > 5.0 && std::abs(v(i)) > min_abs_err) {
          if (norm_res > max_norm_res) {
            max_norm_res = norm_res;
            worst_row = i;
          }
        }
      }
    }

    if (max_norm_res > 5.0 && d > 3 && retry < 3 && worst_row >= 0 && worst_row < static_cast<Eigen::Index>(dd.rows.size())) {
      // 排除最大残差卫星并重试
      const auto bad_sat = dd.rows[static_cast<std::size_t>(worst_row)].target;
      excluded_rows.push_back(dd.rows[static_cast<std::size_t>(worst_row)]);

      // 从候选状态中移除该卫星的模糊度
      std::vector<AmbiguityKey> keys_rm;
      for (const auto& amb : candidate.layout.ambiguities) {
        if (amb.target == bad_sat) {
          keys_rm.push_back(amb);
        }
      }
      if (!keys_rm.empty()) {
        candidate = remove_ambiguities(candidate, keys_rm);
      }

      // 从 current_rows 中移除该卫星
      std::vector<models::StationSignalRow> next_rows;
      for (const auto& row : current_rows) {
        if (row.measurement.satellite != bad_sat) {
          next_rows.push_back(row);
        }
      }
      current_rows = std::move(next_rows);
      continue;
    }

    // 全局门禁必须在提交前生效；局部粗差不能因达到剔除预算而获准通过。
    if (!std::isfinite(nis) || nis > nis_thresh || max_norm_res > 5.0) {
      sol.nis = nis;
      sol.nis_threshold = nis_thresh;
      sol.filter_action = "rollback_quality_rejected";
      add_reason_unique(sol.reasons, Reason::QualityRejected);
      last_diag_.action = sol.filter_action;
      last_diag_.nis = nis;
      last_diag_.nis_threshold = nis_thresh;
      last_diag_.excluded_rows = excluded_rows;
      return sol;
    }

    // 检验通过
    final_x_post = x_post;
    final_P_post = P_post;
    final_nis = nis;
    final_nis_thresh = nis_thresh;
    final_code_rms = code_rms;
    final_phase_rms = phase_rms;
    final_m = static_cast<int>(m);
    final_ephemeris_ids = dd.ephemeris_ids;
    update_success = true;
    break;
  }

  if (!update_success) {
    // 原子回滚：committed_ 保持严格不变
    add_reason_unique(sol.reasons, Reason::NumericFailure);
    sol.status = SolutionStatus::Invalid;
    sol.filter_action = "rollback";
    last_diag_.action = "rollback_numeric_failure";
    return sol;
  }

  // 10. 提交事务
  if (config_.ambiguity.options.subset_mode == ambiguity::SubsetMode::Shadow)
    sol.predicted_position_ecef_m = pred_opt->x.head<3>();
  candidate.x = final_x_post;
  candidate.covariance = final_P_post;
  candidate.time = epoch_time;
  committed_ = candidate;  // 原子提交候选状态。
  ref_selector_ = candidate_selector;

  // 组装解算输出
  sol.status = SolutionStatus::Float;
  sol.position_ecef_m = candidate.x.head<3>();
  sol.position_covariance_m2 = candidate.covariance.topLeftCorner<3, 3>();
  if (candidate.layout.kinematic && candidate.x.size() >= 6) {
    sol.velocity_ecef_m_s = candidate.x.segment<3>(3);
  }
  sol.reference_satellite = current_ref;
  sol.ambiguity_count = candidate.layout.num_ambiguities();
  sol.state_dimension = static_cast<int>(candidate.x.size());
  if (sol.filter_action != "augment_new_arcs") {
    sol.filter_action = "measurement_update";
  }
  sol.nis = final_nis;
  sol.nis_threshold = final_nis_thresh;
  sol.ephemeris_ids = std::move(final_ephemeris_ids);

  sol.fit.rows = final_m;
  // 创新检验自由度为观测维数，不能混作单历元最小二乘 m-3。
  sol.fit.dof = final_m;
  sol.fit.code_rms_m = final_code_rms;
  sol.fit.phase_rms_m = final_phase_rms;
  sol.fit.weighted_sse = final_nis;
  if (sol.fit.dof > 0) {
    sol.fit.variance_factor = final_nis / static_cast<double>(sol.fit.dof);
  }

  last_diag_.action = "measurement_update";
  last_diag_.state_dim = static_cast<std::size_t>(candidate.x.size());
  last_diag_.num_ambiguities = candidate.layout.ambiguities.size();
  last_diag_.nis = final_nis;
  last_diag_.nis_threshold = final_nis_thresh;
  last_diag_.measurement_dof = final_m;
  last_diag_.code_rms_m = final_code_rms;
  last_diag_.phase_rms_m = final_phase_rms;
  last_diag_.reference_sat = current_ref;
  last_diag_.excluded_rows = excluded_rows;

  return sol;
}

Solution FloatFilter::process(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality,
    const quality::GroupReferenceDecisions& reference_decisions,
    const core::Ecef& rover_seed,
    const std::string& base_coord_id) {
  return process_grouped(geometry_rows, epoch_time, base_pos, base_quality,
                         rover_quality, reference_decisions, rover_seed, base_coord_id);
}

const std::vector<models::StationSignalRow>& FloatFilter::last_geometry_rows() const noexcept {
  return last_geometry_rows_;
}

}  // namespace rtk::estimation
