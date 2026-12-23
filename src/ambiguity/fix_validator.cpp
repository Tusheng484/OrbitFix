#include "rtk/ambiguity/fix_candidates.hpp"
#include "rtk/ambiguity/fix_validator.hpp"
#include "rtk/ambiguity/conditional_fix.hpp"
#include "rtk/ambiguity/lambda.hpp"
#include "rtk/models/double_difference.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/QR>

namespace rtk::ambiguity {

namespace {

inline constexpr double kPi = 3.14159265358979323846;

bool is_finite_vec(const Eigen::VectorXd& v) {
  return v.allFinite();
}

bool is_finite_mat(const Eigen::MatrixXd& m) {
  return m.allFinite();
}

}  // namespace

FixAttempt attempt_grouped_fix(
    const estimation::FloatState& float_state,
    const estimation::Solution& float_solution,
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& rover_quality,
    const quality::QualityEpoch& base_quality,
    const models::ModelConfig& model_cfg,
    const std::vector<models::DdGroupKey>& required_groups,
    const FixOptions& options) {
  // 固定验证器是只读事务：先在 float_state 上完成组/弧/质量准入，再对每个
  // 候选提取 Qaa 做 LAMBDA 搜索；只有固定后残差和位置/速度位移均通过，
  // 才返回 ConditionalFix。输入滤波状态不会被写回。
  FixAttempt result;
  FixDiagnostics& diag = result.diagnostics;

  // 1. 历元解状态与滤波动作前置准入：拒绝初始化、回滚或无测量更新的快照。
  if (float_solution.status != estimation::SolutionStatus::Float) {
    diag.reason = "ineligible_solution_status";
    return result;
  }

  if (float_solution.filter_action != "measurement_update" &&
      float_solution.filter_action != "measurement_update_with_new_arcs" &&
      float_solution.filter_action != "epoch_solve") {
    diag.reason = "ineligible_filter_action";
    return result;
  }

  // 2. 状态向量与协方差有限性和维度一致性防线（R23）；布局列数必须
  // 能覆盖所有索引，避免后续候选抽取越界。
  if (!is_finite_vec(float_state.x) || !is_finite_mat(float_state.covariance)) {
    diag.reason = "state_not_finite";
    return result;
  }

  const auto& layout = float_state.layout;
  if (float_state.covariance.rows() != float_state.covariance.cols() ||
      float_state.x.size() != float_state.covariance.rows() ||
      float_state.x.size() < static_cast<Eigen::Index>(layout.size())) {
    diag.reason = "dimension_mismatch";
    return result;
  }

  if (layout.ambiguities.empty()) {
    diag.reason = "no_ambiguities";
    return result;
  }

  // 3. 硬件配对兼容性检查与双差组解析；每个组必须有唯一参考星，且偏差类
  // 与当前接收机配对模型一致。
  const std::string pair_class = options.receiver_pair_class;
  if (pair_class.empty() || pair_class == "unknown") {
    diag.reason = "incompatible_fix_group";
    return result;
  }

  auto group_of = [](const estimation::AmbiguityKey& ambiguity)
      -> std::optional<models::DdGroupKey> {
    if (ambiguity.group.has_value()) return ambiguity.group;
    const auto profile = models::dual_profile(ambiguity.signal.constellation());
    if (!profile.has_value()) return std::nullopt;
    return models::DdGroupKey{
        profile->constellation, profile->first, profile->second,
        profile->group_bias_class};
  };

  std::map<models::DdGroupKey, core::SatelliteId> group_references;
  std::map<models::DdGroupKey, std::set<core::SatelliteId>> raw_group_targets;
  std::map<std::pair<models::DdGroupKey, core::SatelliteId>, int> target_ambiguity_counts;
  for (const auto& ambiguity : layout.ambiguities) {
    const auto group = group_of(ambiguity);
    if (!group.has_value()) {
      diag.reason = "undeclared_fix_group";
      return result;
    }
    const auto profile = models::dual_profile(group->constellation);
    if (!profile.has_value()) {
      diag.reason = "incompatible_fix_group";
      return result;
    }
    const auto comp = models::compatible_group(*profile, pair_class, profile->broadcast_bias_class);
    if (!comp.has_value() || comp->bias_class != group->bias_class) {
      diag.reason = "incompatible_fix_group";
      return result;
    }
    const auto [reference_it, inserted] =
        group_references.emplace(*group, ambiguity.reference);
    if (!inserted && reference_it->second != ambiguity.reference) {
      diag.reason = "multiple_reference_satellites";
      return result;
    }
    raw_group_targets[*group].insert(ambiguity.target);
    ++target_ambiguity_counts[{*group, ambiguity.target}];
  }

  std::vector<models::DdGroupKey> target_groups = required_groups;
  if (target_groups.empty()) {
    for (const auto& [group, _] : group_references) target_groups.push_back(group);
  }
  std::sort(target_groups.begin(), target_groups.end());
  target_groups.erase(std::unique(target_groups.begin(), target_groups.end()),
                      target_groups.end());

  for (auto it = target_groups.begin(); it != target_groups.end();) {
    const auto& group = *it;
    if (group_references.find(group) == group_references.end()) {
      FixDiagnostics::Group group_diag{group, std::nullopt, 0, 0, "required_group_missing"};
      diag.groups.push_back(group_diag);
      if (!options.allow_single_constellation) {
        diag.reason = "required_group_missing";
        return result;
      }
      it = target_groups.erase(it);
    } else {
      ++it;
    }
  }

  // 4. 一次扫描建立双站仰角、半周标记、双频信号存在性索引，后续逐组筛选
  // 只读取这些快照，确保资格判定与本历元观测一致。
  struct ElevInfo {
    std::optional<double> base_deg;
    std::optional<double> rover_deg;
  };
  std::map<core::SatelliteId, ElevInfo> elev_map;
  std::set<core::SatelliteId> half_cycle_satellites;

  struct SignalPresence {
    bool base = false;
    bool rover = false;
  };
  std::map<std::pair<core::SatelliteId, core::SignalId>, SignalPresence> presence_map;

  for (const auto& row : geometry_rows) {
    const double deg = row.geometry.elevation_rad * (180.0 / kPi);
    if (row.station_id.role == decode::StationRole::Base) {
      elev_map[row.measurement.satellite].base_deg = deg;
    } else if (row.station_id.role == decode::StationRole::Rover) {
      elev_map[row.measurement.satellite].rover_deg = deg;
    }
    if (row.measurement.half_cycle_ambiguous.value_or(false)) {
      half_cycle_satellites.insert(row.measurement.satellite);
    }
    const bool has_meas = row.measurement.pseudorange_m.has_value() &&
                          *row.measurement.pseudorange_m > 0.0 &&
                          row.measurement.phase_cycles.has_value();
    if (has_meas) {
      auto& p = presence_map[{row.measurement.satellite, row.measurement.signal}];
      const bool is_base = (row.station_id.role == decode::StationRole::Base);
      p.base = p.base || is_base;
      p.rover = p.rover || !is_base;
    }
  }

  auto check_sat_qualification = [&](const core::SatelliteId& sat,
                                     const models::DdGroupKey& group,
                                     bool is_target) -> std::string {
    const auto it_elev = elev_map.find(sat);
    if (it_elev == elev_map.end() || !it_elev->second.base_deg.has_value() ||
        !it_elev->second.rover_deg.has_value()) {
      return "missing_geometry_elevation";
    }
    if (*it_elev->second.base_deg < options.min_elevation_deg ||
        *it_elev->second.rover_deg < options.min_elevation_deg) {
      return "elevation_below_threshold";
    }

    if (half_cycle_satellites.find(sat) != half_cycle_satellites.end()) {
      return "half_cycle_ambiguous";
    }

    for (const auto& signal : {group.first, group.second}) {
      const auto it_p = presence_map.find({sat, signal});
      if (it_p == presence_map.end() || !it_p->second.base || !it_p->second.rover) {
        return "missing_dual_code";
      }
    }

    if (is_target) {
      const auto it_cnt = target_ambiguity_counts.find({group, sat});
      if (it_cnt == target_ambiguity_counts.end() || it_cnt->second != 2) {
        return "missing_dual_frequency_ambiguity";
      }
    }

    for (const auto& signal : {group.first, group.second}) {
      const auto* r_qual = rover_quality.find(sat, signal);
      const auto* b_qual = base_quality.find(sat, signal);
      if (!r_qual || !b_qual || !r_qual->is_valid || !b_qual->is_valid) {
        return "arc_quality_invalid";
      }

      if (is_target) {
        const core::SatelliteId ref_sat = group_references.at(group);
        bool matched_arc = false;
        for (const auto& amb : layout.ambiguities) {
          if (amb.target == sat && amb.reference == ref_sat && amb.signal == signal) {
            if (r_qual->arc_id && *r_qual->arc_id == amb.target_rover &&
                b_qual->arc_id && *b_qual->arc_id == amb.target_base) {
              matched_arc = true;
            }
            break;
          }
        }
        if (!matched_arc) {
          return "arc_identity_mismatch";
        }
      } else {
        bool matched_arc = false;
        for (const auto& amb : layout.ambiguities) {
          if (amb.reference == sat && amb.signal == signal) {
            if (r_qual->arc_id && *r_qual->arc_id == amb.reference_rover &&
                b_qual->arc_id && *b_qual->arc_id == amb.reference_base) {
              matched_arc = true;
            }
            break;
          }
        }
        if (!matched_arc) {
          return "arc_identity_mismatch";
        }
      }

      if (r_qual->continuous_seconds < options.min_continuous_seconds ||
          b_qual->continuous_seconds < options.min_continuous_seconds) {
        return "insufficient_continuous_lock";
      }
    }

    return "";
  };

  // 5. 逐组筛选参考星与目标星：两站仰角、双频码/相位、ArcId、连续锁定
  // 时长都必须满足门限；allow_partial 才允许丢弃不合格目标星（PAR）。
  std::vector<GroupEligibility> eligibility;
  eligibility.reserve(target_groups.size());

  for (const auto& group : target_groups) {
    FixDiagnostics::Group group_diag{group, std::nullopt, 0, 0, {}};
    const auto ref_sat = group_references.at(group);
    group_diag.reference = ref_sat;

    const std::string ref_fail = check_sat_qualification(ref_sat, group, /*is_target=*/false);
    if (!ref_fail.empty()) {
      group_diag.exclusion_reason = ref_fail;
      eligibility.push_back({group, ref_sat, {}, {}, ref_fail});
      diag.groups.push_back(std::move(group_diag));
      continue;
    }

    std::vector<core::SatelliteId> good_targets;
    std::string primary_target_disqualification;

    for (const auto& target : raw_group_targets[group]) {
      const std::string target_fail = check_sat_qualification(target, group, /*is_target=*/true);
      if (target_fail.empty()) {
        good_targets.push_back(target);
      } else {
        if (primary_target_disqualification.empty()) {
          primary_target_disqualification = target_fail;
        }
      }
    }

    std::sort(good_targets.begin(), good_targets.end());
    const std::size_t n_good = good_targets.size();
    group_diag.satellites = 1 + n_good;
    group_diag.integer_dimension = 2 * n_good;

    const bool partial_blocked =
        !options.allow_partial && n_good < raw_group_targets[group].size();
    GroupEligibility snapshot{group, ref_sat, std::move(good_targets), {}, {}};
    if (!partial_blocked && snapshot.can_contribute(options)) {
      snapshot.columns = select_group_columns(layout, snapshot);
    } else if (group_diag.satellites < options.min_satellites) {
      if (1 + raw_group_targets[group].size() < options.min_satellites) {
        group_diag.exclusion_reason = "insufficient_satellites";
      } else {
        group_diag.exclusion_reason = primary_target_disqualification.empty()
                                          ? "insufficient_satellites"
                                          : primary_target_disqualification;
      }
    } else if (n_good < options.min_dd_directions) {
      group_diag.exclusion_reason = "insufficient_dd_directions";
    } else if (!options.allow_partial && n_good < raw_group_targets[group].size()) {
      group_diag.exclusion_reason = primary_target_disqualification.empty()
                                        ? "insufficient_satellites"
                                        : primary_target_disqualification;
    }

    snapshot.exclusion_reason = group_diag.exclusion_reason;
    eligibility.push_back(std::move(snapshot));
    diag.groups.push_back(std::move(group_diag));
  }

  // 6–7. 候选仅依赖本历元资格快照。保留旧版首个失败原因的优先级。
  const auto candidates_to_try = build_candidates(eligibility, options);
  if (candidates_to_try.empty()) {
    const auto contributors = std::count_if(eligibility.begin(), eligibility.end(),
        [&](const auto& group) { return group.can_contribute(options); });
    if (contributors == 0 || (!options.allow_single_constellation &&
                              static_cast<std::size_t>(contributors) < target_groups.size())) {
      for (const auto& gd : diag.groups) {
        if (!gd.exclusion_reason.empty()) {
          diag.reason = gd.exclusion_reason;
          return result;
        }
      }
      diag.reason = "insufficient_satellites";
    } else {
      diag.reason = contributors > 1 ? "insufficient_dd_directions" : "insufficient_satellites";
    }
    return result;
  }

  // 8. 候选执行体：从完整浮点协方差抽取 Qaa，搜索两个整数候选，随后把
  // 最优整数条件化回位置/速度等非整数状态，并用原始双差重算验后残差。
  struct CandFixResult {
    const char* stage = "geometry";
    bool success = false;
    std::string reason;
    std::uint64_t nodes = 0;
    std::optional<double> ratio;
    std::optional<double> s1;
    std::optional<double> s2;
    std::size_t dimension = 0;
    std::optional<ConditionalFix> fixed;
    std::optional<core::Ecef> velocity_delta_m_s;
    std::optional<core::Ecef> velocity_cov_eigenvalues_m2_s2;
    std::optional<double> velocity_cov_condition;
    std::optional<double> velocity_mahalanobis2;
    std::optional<double> fixed_residual_weighted_sse;
    std::optional<std::size_t> fixed_residual_rows;
  };

  auto try_candidate = [&](const FixCandidate& cand, std::uint64_t budget) -> CandFixResult {
    CandFixResult cres;

    const auto& cand_refs = cand.references;
    const auto& candidate_targets = cand.targets;

    const core::Ecef rover_pos(float_state.x(0), float_state.x(1), float_state.x(2));
    const models::DdSystem dd_float = models::build_grouped_double_difference(
        geometry_rows, layout, rover_pos, base_pos, &float_state.x, model_cfg, cand_refs,
        &candidate_targets);

    const auto llt_R = dd_float.covariance_m2.llt();
    if (llt_R.info() != Eigen::Success) {
      cres.reason = "covariance_not_spd";
      return cres;
    }

    // 先对白化后的双差位置列做秩检查；固定流程不能用秩亏的几何验证候选。
    const auto Hp = dd_float.jacobian.block(0, 0, dd_float.jacobian.rows(), 3);
    const Eigen::MatrixXd whitened_Hp = llt_R.matrixL().solve(Hp);
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(whitened_Hp);
    qr.setThreshold(1e-5);
    if (qr.rank() < 3) {
      cres.reason = "position_rank_deficient";
      return cres;
    }

    cres.stage = "state";
    const auto& amb_columns = cand.columns;
    for (const int col : amb_columns) {
      if (col < 0 || col >= float_state.x.size()) {
        cres.reason = "ambiguity_column_invalid";
        return cres;
      }
    }

    // 候选模糊度的列顺序同时用于 a_float、Qaa 和整数候选，必须保持一致。
    const std::size_t n_amb = amb_columns.size();
    cres.dimension = n_amb;

    Eigen::VectorXd a_float(static_cast<Eigen::Index>(n_amb));
    Eigen::MatrixXd Qaa(static_cast<Eigen::Index>(n_amb), static_cast<Eigen::Index>(n_amb));
    for (std::size_t i = 0; i < n_amb; ++i) {
      a_float(static_cast<Eigen::Index>(i)) = float_state.x(amb_columns[i]);
      for (std::size_t j = 0; j < n_amb; ++j) {
        Qaa(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
            float_state.covariance(amb_columns[i], amb_columns[j]);
      }
    }

    cres.stage = "covariance";
    auto llt_Qaa = Qaa.llt();
    if (llt_Qaa.info() != Eigen::Success) {
      cres.reason = "qaa_not_spd";
      return cres;
    }

    cres.stage = "search";
    SearchOptions search_opts;
    search_opts.max_nodes = budget;
    const auto search_res = lambda_search(a_float, Qaa, search_opts);
    cres.nodes = search_res.visited_nodes;

    if (search_res.status == SearchStatus::SearchIncomplete) {
      cres.reason = "search_incomplete";
      return cres;
    }
    if (search_res.status != SearchStatus::Complete) {
      cres.reason = "search_failed";
      return cres;
    }
    if (search_res.candidates.size() < 2) {
      cres.reason = "insufficient_candidates";
      return cres;
    }

    const double s1 = search_res.candidates[0].cost;
    const double s2 = search_res.candidates[1].cost;
    cres.stage = "ratio";
    cres.s1 = s1;
    cres.s2 = s2;

    // 正常情形使用 s2/s1；当 s1 近零时改用绝对代价差，避免除零放大。
    if (s1 > options.ratio_s1_epsilon) {
      const double ratio = s2 / s1;
      cres.ratio = ratio;
      if (ratio < options.ratio_threshold) {
        cres.reason = "ratio_test_failed";
        return cres;
      }
    } else {
      cres.ratio = std::nullopt;
      if (s2 - s1 <= options.ratio_s2_diff_epsilon) {
        cres.reason = "near_zero_candidates_tied";
        return cres;
      }
    }

    cres.stage = "conditioning";
    const auto& best_integers = search_res.candidates[0].cycles;
    auto cond_opt = condition_on_integers(float_state, amb_columns, best_integers);
    if (!cond_opt.has_value()) {
      cres.reason = "condition_estimation_failed";
      return cres;
    }
    const ConditionalFix& fixed_fix = *cond_opt;

    cres.stage = "residual";
    const core::Ecef fixed_rover_pos(fixed_fix.x(0), fixed_fix.x(1), fixed_fix.x(2));
    const models::DdSystem dd_fixed = models::build_grouped_double_difference(
        geometry_rows, layout, fixed_rover_pos, base_pos, &fixed_fix.x, model_cfg, cand_refs,
        &candidate_targets);

    const auto llt_Rfixed = dd_fixed.covariance_m2.llt();
    if (llt_Rfixed.info() != Eigen::Success) {
      cres.reason = "covariance_not_spd";
      return cres;
    }

    const auto& v = dd_fixed.residual_m;
    const auto m_rows = v.size();
    if (m_rows == 0) {
      cres.reason = "global_chi2_rejected";
      return cres;
    }

    // 固定后全局统计量 v^T R^-1 v 必须与观测维数同量级。
    const double v_Rinv_v = v.dot(llt_Rfixed.solve(v));
    cres.fixed_residual_weighted_sse = v_Rinv_v;
    cres.fixed_residual_rows = static_cast<std::size_t>(m_rows);
    const double max_chi2 = static_cast<double>(m_rows) +
                            options.max_global_residual_chi2_factor *
                                std::sqrt(2.0 * static_cast<double>(m_rows));
    if (v_Rinv_v > max_chi2 || !std::isfinite(v_Rinv_v)) {
      cres.reason = "global_chi2_rejected";
      return cres;
    }

    for (Eigen::Index i = 0; i < m_rows; ++i) {
      const double R_ii = dd_fixed.covariance_m2(i, i);
      if (R_ii <= 0.0 || !std::isfinite(R_ii)) {
        cres.reason = "single_residual_rejected";
        return cres;
      }
      const double norm_res = std::abs(v(i)) / std::sqrt(R_ii);
      if (norm_res > options.max_single_residual_sigma) {
        cres.reason = "single_residual_rejected";
        return cres;
      }
    }

    // 用浮点/固定位置协方差差异加模型底噪构造位移 Mahalanobis 检验，
    // 通过特征分解处理半正定方向而不显式求逆。
    cres.stage = "position";
    const Eigen::Vector3d delta_p = fixed_fix.x.head<3>() - float_state.x.head<3>();
    const Eigen::Matrix3d delta_Qpp =
        float_state.covariance.block<3, 3>(0, 0) - fixed_fix.covariance.block<3, 3>(0, 0) +
        Eigen::Matrix3d::Identity() * options.position_model_floor_m2;

    const Eigen::Matrix3d sym_delta_Qpp = 0.5 * (delta_Qpp + delta_Qpp.transpose()).eval();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(sym_delta_Qpp);
    if (eig.info() != Eigen::Success) {
      cres.reason = "mahalanobis_position_eigen_failed";
      return cres;
    }

    const auto& eigvals = eig.eigenvalues();
    const double max_eigval = std::max(eigvals(2), 1.0);
    const double null_tol = 1e-12 * max_eigval;

    double maha_p2 = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double val = eigvals(k);
      const double proj = eig.eigenvectors().col(k).dot(delta_p);
      if (val > null_tol) {
        maha_p2 += (proj * proj) / val;
      } else {
        if (std::abs(proj) > 1e-6) {
          cres.reason = "mahalanobis_position_nullspace_rejected";
          return cres;
        }
      }
    }

    if (maha_p2 > options.max_position_mahalanobis2 || !std::isfinite(maha_p2)) {
      cres.reason = "mahalanobis_position_rejected";
      return cres;
    }

    cres.stage = "velocity";
    if (layout.kinematic && float_state.x.size() >= 6) {
      const Eigen::Vector3d delta_v = fixed_fix.x.segment<3>(3) - float_state.x.segment<3>(3);
      cres.velocity_delta_m_s = delta_v;
      const Eigen::Matrix3d delta_Qvv =
          float_state.covariance.block<3, 3>(3, 3) - fixed_fix.covariance.block<3, 3>(3, 3);
      const Eigen::Matrix3d sym_delta_Qvv = 0.5 * (delta_Qvv + delta_Qvv.transpose()).eval();
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_v(sym_delta_Qvv);
      if (eig_v.info() != Eigen::Success) {
        if (options.velocity_gate_enabled) {
          cres.reason = "mahalanobis_velocity_rejected";
          return cres;
        }
      } else {
        const auto& eigvals_v = eig_v.eigenvalues();
        cres.velocity_cov_eigenvalues_m2_s2 = eigvals_v;
        if (eigvals_v(0) > 0.0) {
          cres.velocity_cov_condition = eigvals_v(2) / eigvals_v(0);
        }
        const double max_eigval_v = std::max(eigvals_v(2), 1.0);
        const double null_tol_v = 1e-12 * max_eigval_v;
        double maha_v2 = 0.0;
        for (int k = 0; k < 3; ++k) {
          const double val = eigvals_v(k);
          const double proj = eig_v.eigenvectors().col(k).dot(delta_v);
          if (val > null_tol_v) {
            maha_v2 += (proj * proj) / val;
          } else if (std::abs(proj) > 1e-6 && options.velocity_gate_enabled) {
              cres.velocity_mahalanobis2 = std::numeric_limits<double>::infinity();
              cres.reason = "mahalanobis_velocity_rejected";
              return cres;
          }
        }
        cres.velocity_mahalanobis2 = maha_v2;
        if (options.velocity_gate_enabled &&
            (maha_v2 > options.max_velocity_mahalanobis2 || !std::isfinite(maha_v2))) {
          cres.reason = "mahalanobis_velocity_rejected";
          return cres;
        }
      }
    }

    cres.stage = "accepted";
    cres.success = true;
    cres.reason = "accepted";
    cres.fixed = std::move(cond_opt);
    return cres;
  };

  // Only the production pass can publish a conditioned state. Keep just the
  // audit fields for shadow, scoped to this immutable epoch and these options.
  const auto assess = [](const FixCandidate& candidate, const CandFixResult& trial) {
    CandidateAssessment audit;
    audit.groups = candidate.groups;
    audit.columns = candidate.columns;
    audit.nodes = trial.nodes;
    audit.stage = trial.stage;
    audit.reason = trial.reason;
    audit.ratio = trial.ratio;
    if (trial.fixed) {
      audit.position = trial.fixed->x.head<3>();
      audit.position_covariance = trial.fixed->covariance.topLeftCorner<3, 3>();
      for (int col : trial.fixed->conditioned_columns) {
        audit.integers.push_back(static_cast<std::int64_t>(std::round(trial.fixed->x(col))));
      }
    }
    return audit;
  };
  struct Evaluated {
    const FixCandidate* candidate;  // Owned by the const candidates_to_try vector.
    CandidateAssessment audit;
  };
  std::vector<Evaluated> evaluated;

  // 9. 按候选顺序尝试并记录每次搜索/门禁结果；成功后只返回首个通过候选。
  CandFixResult first_fail_res;

  for (const auto& cand : candidates_to_try) {
    auto cres = try_candidate(cand, options.max_search_nodes);
    if (options.subset_mode == SubsetMode::Shadow) {
      evaluated.push_back({&cand, assess(cand, cres)});
    }
    FixDiagnostics::Candidate candidate_diag{
        cand.name, cand.groups, cres.success, cres.reason, cres.ratio, cres.s1,
        cres.s2, cres.dimension, cres.nodes, cres.velocity_delta_m_s,
        cres.velocity_cov_eigenvalues_m2_s2, cres.velocity_cov_condition,
        cres.velocity_mahalanobis2, cres.fixed_residual_weighted_sse,
        cres.fixed_residual_rows};
    diag.candidates.push_back(std::move(candidate_diag));
    if (cres.success) {
      diag.eligible = true;
      diag.accepted = true;
      diag.reason = "accepted";
      diag.dimension = cres.dimension;
      diag.nodes = cres.nodes;
      diag.s1 = cres.s1;
      diag.s2 = cres.s2;
      diag.ratio = cres.ratio;
      result.fixed = std::move(cres.fixed);

      for (auto& gd : diag.groups) {
        const bool included =
            std::find(cand.groups.begin(), cand.groups.end(), gd.key) != cand.groups.end();
        if (!included && gd.exclusion_reason.empty()) {
          gd.exclusion_reason = "single_constellation_fallback";
        }
      }
      break;
    }

    if (first_fail_res.reason.empty()) {
      first_fail_res = std::move(cres);
    }
  }

  if (!diag.accepted) {
    // 若候选集全部未通过，记录首选尝试的诊断信息
    diag.eligible = true;
    diag.accepted = false;
    diag.reason = first_fail_res.reason.empty() ? "search_failed" : first_fail_res.reason;
    diag.dimension = first_fail_res.dimension;
    diag.nodes = first_fail_res.nodes;
    diag.s1 = first_fail_res.s1;
    diag.s2 = first_fail_res.s2;
    diag.ratio = first_fail_res.ratio;
  }

  // 10. Shadow has its own logical node budget. A smaller budget can only
  // reuse a trial that stopped before its limit and fits the remaining debit.
  if (options.subset_mode == SubsetMode::Shadow) {
    auto remaining = options.max_search_nodes;
    for (const auto& candidate : build_shadow_candidates(eligibility, options)) {
      auto& audit = diag.shadow.emplace_back();
      if (!remaining) {
        audit.groups = candidate.groups;
        audit.columns = candidate.columns;
        audit.stage = "not_attempted";
        audit.reason = "budget_exhausted";
        continue;
      }
      const auto match = std::find_if(evaluated.begin(), evaluated.end(), [&](const Evaluated& e) {
        const auto& prior = *e.candidate;
        return e.audit.nodes <= remaining && prior.groups == candidate.groups &&
               prior.columns == candidate.columns && prior.references == candidate.references &&
               prior.targets == candidate.targets;
      });
      if (match != evaluated.end()) {
        audit = std::move(match->audit);
        ++diag.shadow_reused;
      } else {
        audit = assess(candidate, try_candidate(candidate, remaining));
      }
      remaining -= audit.nodes;
      audit.remaining = remaining;
    }
    SelectionPolicy policy;
    policy.consistency = false;
    diag.trace_selection = select_candidate(diag.shadow, policy);
    policy.consistency = true;
    policy.prediction = float_solution.predicted_position_ecef_m;
    diag.prediction = policy.prediction;
    policy.startup_prediction_covariance_m2 = float_solution.startup_prediction_covariance_m2;
    diag.startup_prediction_covariance_m2 = policy.startup_prediction_covariance_m2;
    diag.consistent_selection = select_candidate(diag.shadow, policy);
  }

  return result;
}

FixAttempt attempt_gps_fix(
    const estimation::FloatState& float_state,
    const estimation::Solution& float_solution,
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& rover_quality,
    const quality::QualityEpoch& base_quality,
    const models::ModelConfig& model_cfg,
    const FixOptions& options) {
  std::vector<models::DdGroupKey> required = float_state.layout.groups;
  if (required.empty()) {
    const auto profile = models::dual_profile(core::Constellation::GPS);
    if (profile.has_value()) {
      required.push_back(models::DdGroupKey{core::Constellation::GPS, profile->first,
                                            profile->second, "gps_1c2w"});
    }
  }
  return attempt_grouped_fix(float_state, float_solution, geometry_rows, base_pos,
                             rover_quality, base_quality, model_cfg, required, options);
}

}  // namespace rtk::ambiguity
