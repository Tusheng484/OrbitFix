#include "rtk/estimation/float_wls.hpp"

#include "rtk/core/time_system.hpp"
#include "rtk/estimation/weighted_ls.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/models/signal_profile.hpp"

#include <Eigen/Cholesky>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <vector>

namespace rtk::estimation {

namespace {

inline constexpr double kPi = 3.14159265358979323846;

void add_reason_unique(std::vector<Reason>& reasons, Reason r) {
  if (std::find(reasons.begin(), reasons.end(), r) == reasons.end()) {
    reasons.push_back(r);
  }
}

struct DualObsPair {
  const decode::SignalMeasurement* m1 = nullptr;
  const decode::SignalMeasurement* m2 = nullptr;
  const models::Geometry* g1 = nullptr;
  const models::Geometry* g2 = nullptr;
  double tgd1_s = 0.0;
  double tgd2_s = 0.0;

  [[nodiscard]] bool has_dual() const noexcept {
    return m1 && m2 && g1 && g2 &&
           m1->pseudorange_m.has_value() && *m1->pseudorange_m > 0.0 &&
           m2->pseudorange_m.has_value() && *m2->pseudorange_m > 0.0 &&
           m1->phase_cycles.has_value() && m2->phase_cycles.has_value();
  }
};

struct SatCandidateObs {
  core::SatelliteId sat;
  DualObsPair base;
  DualObsPair rover;
  double min_elevation_rad = 0.0;
};

struct PairCandidate {
  core::SatelliteId sat;
  std::shared_ptr<const navigation::BroadcastEphemeris> eph;
  decode::SignalMeasurement base_m1;
  decode::SignalMeasurement base_m2;
  decode::SignalMeasurement rover_m1;
  decode::SignalMeasurement rover_m2;
  models::DualSignalProfile profile;
};

}  // namespace

FloatWlsResult solve_grouped_float_wls(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const core::Ecef& rover_seed,
    const models::ModelConfig& model_cfg,
    const models::GroupReferences& explicit_references,
    const std::string& base_coord_id,
    const std::string& residual_atmosphere,
    double iono_prior_sigma_m,
    const quality::QualityEpoch* base_q,
    const quality::QualityEpoch* rover_q,
    const std::string& base_station_name,
    const std::string& rover_station_name) {
  // 底层接口接收已经计算好的站端 Geometry；它只负责按星座/信号组织双差，
  // 估计 3D ECEF 与浮点模糊度，并把最终观测行原样保存在 result 中供验后使用。
  FloatWlsResult result;
  result.geometry_rows = geometry_rows;
  Solution& sol = result.solution;
  sol.time = epoch_time;
  sol.status = SolutionStatus::Invalid;
  sol.estimator = "multignss_float_wls";
  sol.state_model = "epoch_position_wls";
  sol.base_coordinate_id = base_coord_id;

  // 1. 验证基站与种子坐标有效性；二者都是米制 ECEF，不能用零向量初始化。
  if (!base_pos.allFinite() || base_pos.norm() <= 1000.0) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return result;
  }
  if (!rover_seed.allFinite() || rover_seed.norm() <= 1000.0) {
    add_reason_unique(sol.reasons, Reason::SeedMissing);
    return result;
  }

  // 2. 聚合每颗卫星在基站/流动站的两路信号、几何和群延迟；指针只指向
  // geometry_rows 中仍存活的观测，函数全程不修改输入行。
  std::map<core::SatelliteId, std::pair<DualObsPair, DualObsPair>> sat_pairs;
  for (const auto& row : geometry_rows) {
    const auto prof = models::dual_profile(row.measurement.satellite.constellation());
    if (!prof.has_value()) {
      continue;
    }
    auto& p = sat_pairs[row.measurement.satellite];
    auto& dual = (row.station_id.role == decode::StationRole::Rover) ? p.second : p.first;
    if (row.measurement.signal == prof->first) {
      dual.m1 = &row.measurement;
      dual.g1 = &row.geometry;
      dual.tgd1_s = row.tgd_s;
    } else if (row.measurement.signal == prof->second) {
      dual.m2 = &row.measurement;
      dual.g2 = &row.geometry;
      dual.tgd2_s = row.tgd_s;
    }
  }

  // 3. 确定双频分组：显式参考映射限定待评估组；否则按观测中出现的支持
  // 星座自动建立默认组，并按 DdGroupKey 排序保证状态列和诊断稳定。
  // 若提供了 explicit_references，以其包含的组为准；
  // 否则，自动为观测数据中存在的所有支持星座构建默认组。
  std::vector<models::DdGroupKey> groups_to_eval;
  if (!explicit_references.empty()) {
    for (const auto& [g, _] : explicit_references) {
      groups_to_eval.push_back(g);
    }
  } else {
    std::set<core::Constellation> constellations;
    for (const auto& [sat, _] : sat_pairs) {
      constellations.insert(sat.constellation());
    }
    for (const auto c : constellations) {
      const auto prof = models::dual_profile(c);
      if (prof.has_value()) {
        groups_to_eval.push_back(models::DdGroupKey{c, prof->first, prof->second, prof->group_bias_class});
      }
    }
  }
  std::sort(groups_to_eval.begin(), groups_to_eval.end());

  const double min_el_rad = model_cfg.elevation_deg * (kPi / 180.0);

  models::GroupReferences active_refs;
  std::map<models::DdGroupKey, std::vector<core::SatelliteId>> group_targets;

  for (const auto& g : groups_to_eval) {
    std::vector<SatCandidateObs> qualified;
    for (const auto& [sat, p] : sat_pairs) {
      if (sat.constellation() != g.constellation) continue;
      const auto& b = p.first;
      const auto& r = p.second;
      if (!b.has_dual() || !r.has_dual()) continue;

      const double el_b = std::min(b.g1->elevation_rad, b.g2->elevation_rad);
      const double el_r = std::min(r.g1->elevation_rad, r.g2->elevation_rad);
      const double min_el = std::min(el_b, el_r);
      if (min_el < min_el_rad) continue;

      qualified.push_back({sat, b, r, min_el});
    }

    // 每组至少需要 1 颗参考星和 1 颗目标星才能形成双差行。
    if (qualified.size() < 2) {
      continue;
    }

    core::SatelliteId ref_sat = qualified[0].sat;
    auto exp_it = explicit_references.find(g);
    if (exp_it != explicit_references.end()) {
      ref_sat = exp_it->second;
      auto it = std::find_if(qualified.begin(), qualified.end(),
                             [&](const SatCandidateObs& c) { return c.sat == ref_sat; });
      if (it == qualified.end()) {
        continue;  // 指定参考星不可用
      }
    } else {
      std::size_t best_idx = 0;
      for (std::size_t i = 1; i < qualified.size(); ++i) {
        const bool candidate_geo = g.constellation == core::Constellation::BeiDou &&
            qualified[i].base.g1->orbit == navigation::OrbitClass::Geo;
        const bool best_geo = g.constellation == core::Constellation::BeiDou &&
            qualified[best_idx].base.g1->orbit == navigation::OrbitClass::Geo;
        if (candidate_geo != best_geo) {
          if (!candidate_geo) best_idx = i;
          continue;
        }
        const double diff = qualified[i].min_elevation_rad - qualified[best_idx].min_elevation_rad;
        if (std::abs(diff) > 1e-12) {
          if (diff > 0.0) best_idx = i;
        } else if (qualified[i].sat.prn() < qualified[best_idx].sat.prn()) {
          best_idx = i;
        }
      }
      ref_sat = qualified[best_idx].sat;
    }

    std::vector<core::SatelliteId> targets;
    for (const auto& q : qualified) {
      if (q.sat != ref_sat) {
        targets.push_back(q.sat);
      }
    }
    std::sort(targets.begin(), targets.end());

    if (!targets.empty()) {
      active_refs.insert_or_assign(g, ref_sat);
      group_targets[g] = std::move(targets);
    }
  }

  // 4. 检查总目标数；至少需要 3 个独立双差方向才可能观测 3D 位置，
  // 实际秩仍由白化设计矩阵在求解时再次判断。
  std::size_t total_targets = 0;
  for (const auto& [_, targets] : group_targets) {
    total_targets += targets.size();
  }

  if (total_targets < 3) {
    add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
    return result;
  }

  // 5. 构造 StateLayout：先固定位置列，再按组/目标/信号追加模糊度，
  // 可选的电离层状态位于末尾，所有 ArcId 与输入质量快照绑定。
  std::string resolved_base_name = base_station_name;
  std::string resolved_rover_name = rover_station_name;
  for (const auto& row : geometry_rows) {
    if ((resolved_base_name.empty() || resolved_base_name == "base") &&
        row.station_id.role == decode::StationRole::Base && !row.station_id.source.empty()) {
      resolved_base_name = row.station_id.source;
    }
    if ((resolved_rover_name.empty() || resolved_rover_name == "rover") &&
        row.station_id.role == decode::StationRole::Rover && !row.station_id.source.empty()) {
      resolved_rover_name = row.station_id.source;
    }
  }
  if (resolved_base_name.empty()) resolved_base_name = "base";
  if (resolved_rover_name.empty()) resolved_rover_name = "rover";

  auto get_arc = [](const quality::QualityEpoch* q, decode::StationRole role, const std::string& st_name,
                    core::SatelliteId sat, core::SignalId sig) -> decode::ArcId {
    if (q) {
      if (auto aid = q->get_arc_id(sat, sig)) {
        return *aid;
      }
    }
    return decode::ArcId{decode::StationId{role, st_name}, sat, sig, 1};
  };

  StateLayout layout;
  layout.kinematic = false;
  for (const auto& [g, targets] : group_targets) {
    layout.groups.push_back(g);
    const auto& ref_sat = active_refs.at(g);
    const auto prof = *models::dual_profile(g.constellation);

    for (const auto& target : targets) {
      const decode::ArcId arc_b1 = get_arc(base_q, decode::StationRole::Base, resolved_base_name, target, prof.first);
      const decode::ArcId arc_r1 = get_arc(rover_q, decode::StationRole::Rover, resolved_rover_name, target, prof.first);
      const decode::ArcId arc_ref_b1 = get_arc(base_q, decode::StationRole::Base, resolved_base_name, ref_sat, prof.first);
      const decode::ArcId arc_ref_r1 = get_arc(rover_q, decode::StationRole::Rover, resolved_rover_name, ref_sat, prof.first);
      layout.ambiguities.push_back(
          AmbiguityKey{prof.first, target, ref_sat, arc_b1, arc_r1, arc_ref_b1, arc_ref_r1,
                       models::default_signal_bias_class(prof.first), g});

      const decode::ArcId arc_b2 = get_arc(base_q, decode::StationRole::Base, resolved_base_name, target, prof.second);
      const decode::ArcId arc_r2 = get_arc(rover_q, decode::StationRole::Rover, resolved_rover_name, target, prof.second);
      const decode::ArcId arc_ref_b2 = get_arc(base_q, decode::StationRole::Base, resolved_base_name, ref_sat, prof.second);
      const decode::ArcId arc_ref_r2 = get_arc(rover_q, decode::StationRole::Rover, resolved_rover_name, ref_sat, prof.second);
      layout.ambiguities.push_back(
          AmbiguityKey{prof.second, target, ref_sat, arc_b2, arc_r2, arc_ref_b2, arc_ref_r2,
                       models::default_signal_bias_class(prof.second), g});
    }

    if (residual_atmosphere == "iono_estimated") {
      for (const auto& target : targets) {
        layout.ionospheres.push_back(models::IonosphereKey{g, target, ref_sat});
      }
    }
  }

  // 6. 初始化状态向量并执行最多 10 次高斯-牛顿重线性化。每轮只用位置
  // 增量判定收敛，模糊度/电离层增量同步写入同一个 x。
  const int n_states = layout.size();
  core::Ecef pos = rover_seed;
  Eigen::VectorXd x = Eigen::VectorXd::Zero(n_states);
  x.head<3>() = pos;

  auto solve_wls_step = [&](const models::DdSystem& dd, const Eigen::VectorXd& current_x) -> LinearFit {
    const int n_iono = layout.num_ionospheres();
    if (n_iono == 0) {
      return weighted_ls(dd.jacobian, dd.residual_m, dd.covariance_m2);
    }

    const auto llt_R = dd.covariance_m2.llt();
    if (llt_R.info() != Eigen::Success) {
      throw NumericFailureError("covariance_m2 is not positive definite");
    }

    const int m_obs = static_cast<int>(dd.residual_m.size());
    const int n_cols = static_cast<int>(dd.jacobian.cols());
    // 电离层先验按单位权白化为 n_iono 行，使其以 sigma_m 软约束当前状态。
    const int total_rows = m_obs + n_iono;

    Eigen::MatrixXd H_aug = Eigen::MatrixXd::Zero(total_rows, n_cols);
    Eigen::VectorXd y_aug = Eigen::VectorXd::Zero(total_rows);

    H_aug.topRows(m_obs) = llt_R.matrixL().solve(dd.jacobian);
    y_aug.head(m_obs) = llt_R.matrixL().solve(dd.residual_m);

    const double inv_sigma_iono = 1.0 / iono_prior_sigma_m;
    const int iono_base = layout.num_pos_states() + layout.num_ambiguities();
    for (int j = 0; j < n_iono; ++j) {
      const int col = iono_base + j;
      H_aug(m_obs + j, col) = inv_sigma_iono;
      y_aug(m_obs + j) = -current_x(col) * inv_sigma_iono;
    }

    LinearFit fit = weighted_ls(H_aug, y_aug,
                                Eigen::MatrixXd::Identity(total_rows, total_rows));
    const Eigen::VectorXd whitened_residual = y_aug - H_aug * fit.correction;
    fit.prior_rows = n_iono;
    fit.prior_weighted_sse = whitened_residual.tail(n_iono).squaredNorm();
    fit.weighted_sse = whitened_residual.head(m_obs).squaredNorm();
    fit.dof = std::max(0, m_obs - (n_cols - n_iono));
    return fit;
  };

  bool converged = false;
  for (int iter = 0; iter < 10; ++iter) {
    try {
      auto dd = models::build_grouped_double_difference(
          geometry_rows, layout, pos, base_pos, &x, model_cfg, active_refs);
      LinearFit fit = solve_wls_step(dd, x);
      const Eigen::Vector3d delta_p = fit.correction.head<3>();
      pos += delta_p;
      x.head<3>() = pos;
      if (n_states > 3) {
        x.tail(n_states - 3) += fit.correction.tail(n_states - 3);
      }

      if (delta_p.norm() < 1e-4) {
        converged = true;
        break;
      }
    } catch (const RankDeficientError&) {
      add_reason_unique(sol.reasons, Reason::RankDeficient);
      return result;
    } catch (const NumericFailureError&) {
      add_reason_unique(sol.reasons, Reason::NumericFailure);
      return result;
    } catch (const std::exception&) {
      add_reason_unique(sol.reasons, Reason::NumericFailure);
      return result;
    }
  }

  if (!converged) {
    add_reason_unique(sol.reasons, Reason::NotConverged);
    return result;
  }

  // 7. 在收敛点重新构建观测和协方差；这一步得到最终残差统计量及完整
  // 状态协方差，而不是复用上一轮线性化点的临时矩阵。
  models::DdSystem final_dd;
  LinearFit final_fit;
  try {
    final_dd = models::build_grouped_double_difference(
        geometry_rows, layout, pos, base_pos, &x, model_cfg, active_refs);
    final_fit = solve_wls_step(final_dd, x);
  } catch (const RankDeficientError&) {
    add_reason_unique(sol.reasons, Reason::RankDeficient);
    return result;
  } catch (const NumericFailureError&) {
    add_reason_unique(sol.reasons, Reason::NumericFailure);
    return result;
  } catch (const std::exception&) {
    add_reason_unique(sol.reasons, Reason::NumericFailure);
    return result;
  }

  // 8. 按双差观测行类型分离码/相位 RMS；两者均已在模型中换算为米。
  double code_sse = 0.0;
  std::size_t code_count = 0;
  double phase_sse = 0.0;
  std::size_t phase_count = 0;

  for (std::size_t i = 0; i < final_dd.rows.size(); ++i) {
    const double r = final_dd.residual_m(static_cast<Eigen::Index>(i));
    if (final_dd.rows[i].carrier_phase) {
      phase_sse += r * r;
      ++phase_count;
    } else {
      code_sse += r * r;
      ++code_count;
    }
  }
  const double code_rms = (code_count > 0) ? std::sqrt(code_sse / static_cast<double>(code_count)) : 0.0;
  const double phase_rms = (phase_count > 0) ? std::sqrt(phase_sse / static_cast<double>(phase_count)) : 0.0;

  // 9. 组装结果
  sol.status = SolutionStatus::Float;
  sol.position_ecef_m = pos;
  sol.position_covariance_m2 = final_fit.covariance.topLeftCorner<3, 3>();
  sol.fit.rows = static_cast<int>(final_dd.rows.size());
  sol.fit.rank = final_fit.rank;
  sol.fit.dof = final_fit.dof;
  sol.fit.weighted_sse = final_fit.weighted_sse;
  sol.fit.prior_rows = final_fit.prior_rows;
  sol.fit.prior_weighted_sse = final_fit.prior_weighted_sse;
  if (final_fit.dof > 0) {
    sol.fit.variance_factor = final_fit.weighted_sse / static_cast<double>(final_fit.dof);
  }
  sol.fit.code_rms_m = code_rms;
  sol.fit.phase_rms_m = phase_rms;
  if (!active_refs.empty()) {
    sol.reference_satellite = active_refs.begin()->second;
  }
  sol.ambiguity_count = layout.num_ambiguities();
  sol.state_dimension = layout.size();
  sol.filter_action = "epoch_solve";
  sol.ephemeris_ids = final_dd.ephemeris_ids;

  FloatState state;
  state.time = epoch_time;
  state.layout = layout;
  state.x = x;
  state.covariance = final_fit.covariance;

  result.solution = sol;
  result.state = state;
  return result;
}

FloatWlsResult solve_grouped_float_wls(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const core::Ecef& rover_seed,
    const models::GroupReferences& explicit_references,
    const quality::QualityEpoch* base_q,
    const quality::QualityEpoch* rover_q) {
  FloatWlsResult result;
  Solution& sol = result.solution;
  sol.status = SolutionStatus::Invalid;
  sol.estimator = (config.systems.size() == 1 && config.systems[0] == "G")
                      ? "gps_float_wls"
                      : "multignss_float_wls";
  sol.navigation_policy = std::string(engine::to_string(config.navigation_policy));

  if (!pair.rover) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return result;
  }
  sol.time = pair.rover->time;
  sol.base_dt_s = static_cast<double>(pair.rover_minus_base_ns) * 1e-9;
  sol.wait_s = static_cast<double>(pair.waited_ns) * 1e-9;

  // 1. 基站与种子有效性核验
  if (!pair.base) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return result;
  }
  if (!config.base_station.has_value() ||
      !config.base_station->arp_ecef_m.allFinite() ||
      config.base_station->arp_ecef_m.norm() <= 1000.0) {
    add_reason_unique(sol.reasons, Reason::BaseMissing);
    return result;
  }
  const core::Ecef base_pos = config.base_station->arp_ecef_m;
  sol.base_coordinate_id = config.base_station->coordinate_id;

  if (!rover_seed.allFinite() || rover_seed.norm() <= 1000.0) {
    add_reason_unique(sol.reasons, Reason::SeedMissing);
    return result;
  }

  // 2. 依据 config.systems 提取各系统双频信号
  const auto available_before =
      (config.navigation_policy == engine::NavigationPolicy::Postprocess)
          ? core::GnssTime::from_gps_week(4000, 0)
          : pair.rover->time;

  std::vector<PairCandidate> common_candidates;

  for (const auto c : models::kSupportedConstellations) {
    if (!config.supports_constellation(c) &&
        !(config.systems.empty() && c == core::Constellation::GPS)) continue;

    const auto prof = models::dual_profile(c);
    if (!prof.has_value()) continue;

    std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                          std::optional<decode::SignalMeasurement>>>
        base_sats;
    for (const auto& sig : pair.base->signals) {
      if (sig.satellite.constellation() != c) continue;
      auto& p = base_sats[sig.satellite];
      if (sig.signal == prof->first) p.first = sig;
      else if (sig.signal == prof->second) p.second = sig;
    }

    std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                          std::optional<decode::SignalMeasurement>>>
        rover_sats;
    for (const auto& sig : pair.rover->signals) {
      if (sig.satellite.constellation() != c) continue;
      auto& p = rover_sats[sig.satellite];
      if (sig.signal == prof->first) p.first = sig;
      else if (sig.signal == prof->second) p.second = sig;
    }

    for (const auto& [sat, r_pair] : rover_sats) {
      const auto b_it = base_sats.find(sat);
      if (b_it == base_sats.end()) continue;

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
        add_reason_unique(sol.reasons, Reason::MissingDualCode);
        continue;
      }

      if (*b_m1->pseudorange_m <= 0.0 || *b_m2->pseudorange_m <= 0.0 ||
          *r_m1->pseudorange_m <= 0.0 || *r_m2->pseudorange_m <= 0.0) {
        add_reason_unique(sol.reasons, Reason::MissingDualCode);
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
        add_reason_unique(sol.reasons, Reason::EphemerisUnavailable);
        continue;
      }

      common_candidates.push_back({sat, sel.ephemeris, *b_m1, *b_m2, *r_m1, *r_m2, *prof});
    }
  }

  // 3. 构建流动站与基准站几何行
  std::vector<models::StationSignalRow> geometry_rows;
  const std::string b_name = (pair.base && !pair.base->station.source.empty()) ? pair.base->station.source : "base";
  const std::string r_name = (pair.rover && !pair.rover->station.source.empty()) ? pair.rover->station.source : "rover";
  const decode::StationId st_base{decode::StationRole::Base, b_name};
  const decode::StationId st_rover{decode::StationRole::Rover, r_name};

  for (const auto& cand : common_candidates) {
    auto b_row = models::build_dual_code_row(
        *cand.eph, pair.base->time, cand.base_m1, cand.base_m2, base_pos, config.model, cand.profile);
    if (!b_row.has_value()) continue;

    auto r_row = models::build_dual_code_row(
        *cand.eph, pair.rover->time, cand.rover_m1, cand.rover_m2, rover_seed, config.model, cand.profile);
    if (!r_row.has_value()) continue;

    const double tgd = cand.eph->first_code_group_delay_s().value_or(0.0);
    geometry_rows.emplace_back(st_base, cand.base_m1, b_row->geometry, tgd);
    geometry_rows.emplace_back(st_base, cand.base_m2, b_row->geometry, tgd);
    geometry_rows.emplace_back(st_rover, cand.rover_m1, r_row->geometry, tgd);
    geometry_rows.emplace_back(st_rover, cand.rover_m2, r_row->geometry, tgd);
  }

  // 4. 执行多系统分组单历元 WLS 求解
  result = solve_grouped_float_wls(
      geometry_rows, pair.rover->time, base_pos, rover_seed,
      config.model, explicit_references, config.base_station->coordinate_id,
      config.residual_atmosphere, config.ionosphere_prior_sigma_m,
      base_q, rover_q, b_name, r_name);

  // 补齐 pair 诊断字段
  result.solution.base_dt_s = sol.base_dt_s;
  result.solution.wait_s = sol.wait_s;
  result.solution.navigation_policy = sol.navigation_policy;
  if (config.systems.size() == 1 && config.systems[0] == "G") {
    result.solution.estimator = "gps_float_wls";
  }

  return result;
}

FloatWlsResult solve_float_wls(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const core::Ecef& rover_seed,
    const models::ModelConfig& model_cfg,
    std::optional<core::SatelliteId> explicit_reference,
    const std::string& base_coord_id,
    const quality::QualityEpoch* base_q,
    const quality::QualityEpoch* rover_q,
    const std::string& base_station_name,
    const std::string& rover_station_name) {
  // 单系统 GPS 模式：保持旧版对 GPS >= 5 颗共同卫星 (d >= 4) 的几何门禁
  std::set<core::SatelliteId> gps_sats;
  const double min_el_rad = model_cfg.elevation_deg * (kPi / 180.0);
  for (const auto& row : geometry_rows) {
    if (row.measurement.satellite.constellation() == core::Constellation::GPS) {
      if (row.geometry.elevation_rad >= min_el_rad) {
        gps_sats.insert(row.measurement.satellite);
      }
    }
  }

  if (gps_sats.size() < 5) {
    FloatWlsResult res;
    res.solution.time = epoch_time;
    res.solution.status = SolutionStatus::Invalid;
    res.solution.estimator = "gps_float_wls";
    res.solution.base_coordinate_id = base_coord_id;
    add_reason_unique(res.solution.reasons, Reason::InsufficientGeometry);
    return res;
  }

  models::GroupReferences refs;
  const auto prof = *models::dual_profile(core::Constellation::GPS);
  const models::DdGroupKey gps_key{core::Constellation::GPS, prof.first, prof.second, "gps_1c2w"};

  if (explicit_reference.has_value()) {
    refs.insert_or_assign(gps_key, *explicit_reference);
  }

  auto res = solve_grouped_float_wls(
      geometry_rows, epoch_time, base_pos, rover_seed, model_cfg, refs, base_coord_id,
      "short_residual", 1.0, base_q, rover_q, base_station_name, rover_station_name);
  res.solution.estimator = "gps_float_wls";
  return res;
}

FloatWlsResult solve_float_wls(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const core::Ecef& rover_seed,
    std::optional<core::SatelliteId> explicit_reference,
    const quality::QualityEpoch* base_q,
    const quality::QualityEpoch* rover_q) {
  models::GroupReferences refs;
  if (explicit_reference.has_value()) {
    const auto prof = *models::dual_profile(core::Constellation::GPS);
    const models::DdGroupKey gps_key{core::Constellation::GPS, prof.first, prof.second, "gps_1c2w"};
    refs.insert_or_assign(gps_key, *explicit_reference);
  }
  auto res = solve_grouped_float_wls(pair, store, config, rover_seed, refs, base_q, rover_q);
  res.solution.estimator = "gps_float_wls";
  return res;
}

}  // namespace rtk::estimation
