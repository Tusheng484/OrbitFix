#include "rtk/models/double_difference.hpp"

#include "rtk/estimation/state_layout.hpp"
#include "rtk/estimation/weighted_ls.hpp"
#include "rtk/models/dd_ionosphere.hpp"
#include "rtk/models/signal_profile.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <vector>

namespace rtk::models {

namespace {

struct StationObs {
  // 指针只借用 geometry_rows 调用期间仍存活的观测和几何对象；tgd_s 单独复制，
  // 避免后续数据结构变化影响当前模型组装。
  const decode::SignalMeasurement* measurement = nullptr;
  const Geometry* geometry = nullptr;
  double tgd_s = 0.0;
};

struct SatellitePairObs {
  StationObs base_first;
  StationObs base_second;
  StationObs rover_first;
  StationObs rover_second;

  [[nodiscard]] bool has_full_dual_freq() const noexcept {
    // 双差行需要两站、两频的伪距和载波相位同时存在且伪距为正；几何缺失同样
    // 视为不可构造，避免后续形成部分填充的行。
    return base_first.measurement && base_second.measurement &&
           rover_first.measurement && rover_second.measurement &&
           base_first.geometry && base_second.geometry &&
           rover_first.geometry && rover_second.geometry &&
           base_first.measurement->pseudorange_m.has_value() &&
           base_second.measurement->pseudorange_m.has_value() &&
           rover_first.measurement->pseudorange_m.has_value() &&
           rover_second.measurement->pseudorange_m.has_value() &&
           base_first.measurement->phase_cycles.has_value() &&
           base_second.measurement->phase_cycles.has_value() &&
           rover_first.measurement->phase_cycles.has_value() &&
           rover_second.measurement->phase_cycles.has_value() &&
           *base_first.measurement->pseudorange_m > 0.0 &&
           *base_second.measurement->pseudorange_m > 0.0 &&
           *rover_first.measurement->pseudorange_m > 0.0 &&
           *rover_second.measurement->pseudorange_m > 0.0;
  }

  [[nodiscard]] DoubleDifferenceQualityAssessment assess_quality(const ModelConfig& cfg) const {
    if (!has_full_dual_freq()) {
      DoubleDifferenceQualityAssessment res;
      res.passed = false;
      res.failure_detail = "incomplete_dual_freq_observables";
      return res;
    }
    return assess_double_difference_quality(
        *base_first.measurement, *base_second.measurement, base_first.geometry->elevation_rad,
        *rover_first.measurement, *rover_second.measurement, rover_first.geometry->elevation_rad,
        cfg);
  }

  [[nodiscard]] bool is_qualified(const ModelConfig& cfg) const noexcept {
    if (!has_full_dual_freq()) {
      return false;
    }
    if (cfg.quality_profile == QualityProfile::Task1Strict) {
      return assess_quality(cfg).passed;
    }
    return true;
  }
};

double compute_variance(
    const decode::SignalMeasurement& meas,
    double elevation_rad,
    bool is_phase,
    double lambda_m,
    const ModelConfig& cfg) {
  // 先验随机模型为 a²+b²/sin²(E)，再用输入跟踪器标准差抬高方差下界；
  // E 限制在 5° 以上以避免低高度角数值爆炸。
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

  // 缺失信噪比或低于门限时将方差放大 4 倍；此处只改变权重，不删除观测。
  if (!meas.cn0_dbhz.has_value() || *meas.cn0_dbhz < cfg.minimum_cn0_dbhz) {
    var *= 4.0;
  }
  return var;
}

struct GroupPlan {
  DdGroupKey group;
  DualSignalProfile profile;
  core::SatelliteId ref_sat;
  std::vector<core::SatelliteId> targets;
};

}  // namespace

DoubleDifferenceQualityAssessment assess_double_difference_quality(
    const decode::SignalMeasurement& base_m1,
    const decode::SignalMeasurement& base_m2,
    double base_elevation_rad,
    const decode::SignalMeasurement& rover_m1,
    const decode::SignalMeasurement& rover_m2,
    double rover_elevation_rad,
    const ModelConfig& cfg) {
  DoubleDifferenceQualityAssessment result;
  result.base = assess_dual_signal_quality(base_m1, base_m2, base_elevation_rad, cfg);
  result.rover = assess_dual_signal_quality(rover_m1, rover_m2, rover_elevation_rad, cfg);

  if (!result.base.passed) {
    result.passed = false;
    result.failure_detail = "base_" + std::string(to_string(result.base.primary_rejection));
  } else if (!result.rover.passed) {
    result.passed = false;
    result.failure_detail = "rover_" + std::string(to_string(result.rover.primary_rejection));
  } else {
    result.passed = true;
    result.failure_detail = "none";
  }
  return result;
}

DdSystem build_grouped_double_difference(
    const std::vector<StationSignalRow>& geometry_rows,
    const estimation::StateLayout& layout,
    const core::Ecef& rover_pos,
    const core::Ecef& base_pos,
    const Eigen::VectorXd* candidate_x,
    const ModelConfig& model_cfg,
    const GroupReferences& refs,
    const GroupTargetSelections* target_selections) {
  if (!rover_pos.allFinite() || rover_pos.norm() <= 1000.0) {
    throw std::invalid_argument("Rover position must be valid and finite");
  }

  if (!base_pos.allFinite() || base_pos.norm() <= 1000.0) {
    throw std::invalid_argument("Base station ARP must be valid and finite");
  }

  // 1. 聚合并索引各卫星在基站与流动站的双频观测；不属于已登记双频配置的
  // 星座/信号直接跳过。
  std::map<core::SatelliteId, SatellitePairObs> sat_obs;
  for (const auto& row : geometry_rows) {
    const auto prof = dual_profile(row.measurement.satellite.constellation());
    if (!prof.has_value()) {
      continue;
    }
    auto& obs = sat_obs[row.measurement.satellite];
    const bool is_rover = (row.station_id.role == decode::StationRole::Rover);
    const bool is_first = (row.measurement.signal == prof->first);
    const bool is_second = (row.measurement.signal == prof->second);

    if (is_rover) {
      if (is_first) obs.rover_first = {&row.measurement, &row.geometry, row.tgd_s};
      else if (is_second) obs.rover_second = {&row.measurement, &row.geometry, row.tgd_s};
    } else {
      if (is_first) obs.base_first = {&row.measurement, &row.geometry, row.tgd_s};
      else if (is_second) obs.base_second = {&row.measurement, &row.geometry, row.tgd_s};
    }
  }

  // 2. 遍历 refs。std::map 按 DdGroupKey 有序，保证组间和后续行布局确定。
  std::vector<GroupPlan> plans;
  for (const auto& [group_key, ref_sat] : refs) {
    const auto prof = dual_profile(group_key.constellation);
    if (!prof.has_value()) {
      continue;
    }

    const auto ref_it = sat_obs.find(ref_sat);
    if (ref_it == sat_obs.end() || !ref_it->second.is_qualified(model_cfg)) {
      // 基准星未检出或缺乏完整双频观测/质量不合格，该组无法构造双差
      continue;
    }

    std::vector<core::SatelliteId> targets;
    if (!layout.ambiguities.empty()) {
      for (const auto& amb : layout.ambiguities) {
        if (amb.reference != ref_sat) continue;
        if (amb.target == ref_sat) continue;
        if (amb.group.has_value() && *amb.group != group_key) continue;
        if (!amb.group.has_value()) {
          if (amb.signal.constellation() != group_key.constellation) continue;
          if (!group_key.bias_class.empty() && amb.bias_class != group_key.bias_class &&
              amb.bias_class != "gps_1c" && amb.bias_class != "gps_2w") {
            continue;
          }
        }
        if (target_selections != nullptr) {
          const auto selected_targets = target_selections->find(group_key);
          if (selected_targets == target_selections->end() ||
              std::find(selected_targets->second.begin(), selected_targets->second.end(),
                       amb.target) == selected_targets->second.end()) {
            continue;
          }
        }
        if (std::find(targets.begin(), targets.end(), amb.target) == targets.end()) {
          const auto it = sat_obs.find(amb.target);
          if (it != sat_obs.end() && it->second.is_qualified(model_cfg)) {
            targets.push_back(amb.target);
          }
        }
      }
    } else {
      for (const auto& [sat, obs] : sat_obs) {
        if (sat.constellation() != group_key.constellation) continue;
        if (sat == ref_sat) continue;
        if (obs.is_qualified(model_cfg)) {
          targets.push_back(sat);
        }
      }
    }

    std::sort(targets.begin(), targets.end());
    if (targets.empty()) {
      // 该组不足以构造双差，明确不贡献行
      continue;
    }

    plans.push_back(GroupPlan{group_key, *prof, ref_sat, std::move(targets)});
  }

  std::size_t total_targets = 0;
  for (const auto& p : plans) {
    total_targets += p.targets.size();
  }

  if (total_targets == 0) {
    throw std::invalid_argument("No qualified target satellites for double differencing");
  }

  // 3. 准备基站与流动站的大地坐标以用于对流层模型；模型关闭时不做无关转换。
  core::Geodetic rover_geo{};
  core::Geodetic base_geo{};
  if (model_cfg.troposphere == models::TroposphereModel::StandardSaastamoinen) {
    rover_geo = core::ecef_to_geodetic(rover_pos);
    base_geo = core::ecef_to_geodetic(base_pos);
  }

  auto eval_site_geom = [&](const core::Ecef& sat_ecef, const core::Ecef& site_pos)
      -> std::pair<double, Eigen::Vector3d> {
    const Eigen::Vector3d diff = sat_ecef - site_pos;
    const double rho = diff.norm();
    Eigen::Vector3d los = Eigen::Vector3d::Zero();
    if (rho > 1e-6) {
      los = diff / rho;
    }
    return {rho, los};
  };

  auto compute_corrected_obs = [&](const decode::SignalMeasurement& meas,
                                   const Geometry& geom,
                                   const core::Geodetic& site_geo,
                                   double tgd_s,
                                   bool is_phase,
                                   double lambda_m,
                                   const DualSignalProfile& profile,
                                   bool is_first) -> double {
    const double c_dt_sat = kSpeedOfLight * geom.satellite_clock_s;
    double trop = 0.0;
    if (model_cfg.troposphere == models::TroposphereModel::StandardSaastamoinen) {
      trop = models::saastamoinen_troposphere(
          site_geo.latitude_rad, site_geo.height_m, geom.elevation_rad);
    }

    if (is_phase) {
      // 相位改正：L_corr = lambda * phi + c * dt_sat - T（不套用码群延迟）
      return lambda_m * (*meas.phase_cycles) + c_dt_sat - trop;
    } else {
      // 码改正：P_corr = P + c * dt_sat - T - code_bias
      double code_bias = 0.0;
      if (profile.constellation == core::Constellation::GPS ||
          profile.constellation == core::Constellation::Galileo) {
        code_bias = kSpeedOfLight * tgd_s;
        if (!is_first) {
          const double ratio = profile.first_hz / profile.second_hz;
          code_bias *= ratio * ratio;
        }
      } else if (profile.constellation == core::Constellation::BeiDou) {
        // BDS 广播钟参考 B3I
        // B1I (第一频) 较 B3I 滞后 TGD1: code_bias = c * TGD1
        // B3I (第二频) 作为参考基准: code_bias = 0.0
        if (is_first) {
          code_bias = kSpeedOfLight * tgd_s;
        } else {
          code_bias = 0.0;
        }
      }
      return (*meas.pseudorange_m) + c_dt_sat - trop - code_bias;
    }
  };

  // 4. 预分配全局系统，并按“目标星相对参考星”的单差再作站间差分。
  const std::size_t total_rows = 4 * total_targets;
  const int n_cols = layout.size();

  DdSystem sys;
  sys.residual_m = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(total_rows));
  sys.jacobian = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(total_rows), n_cols);
  sys.covariance_m2 = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(total_rows),
                                            static_cast<Eigen::Index>(total_rows));
  sys.rows.reserve(total_rows);

  std::set<std::string> eph_id_set;
  std::size_t current_row_offset = 0;

  for (const auto& gp : plans) {
    const auto& ref_obs = sat_obs.at(gp.ref_sat);
    if (!ref_obs.rover_first.geometry->ephemeris_id.empty()) {
      eph_id_set.insert(ref_obs.rover_first.geometry->ephemeris_id);
    }

    const double lambda1 = gp.profile.first_wavelength_m();
    const double lambda2 = gp.profile.second_wavelength_m();

    const auto [ref_rho_r, ref_los_r] = eval_site_geom(
        ref_obs.rover_first.geometry->satellite_receive_ecef_m, rover_pos);
    const auto [ref_rho_b, ref_los_b] = eval_site_geom(
        ref_obs.base_first.geometry->satellite_receive_ecef_m, base_pos);

    const double ref_p1_corr_r = compute_corrected_obs(
        *ref_obs.rover_first.measurement, *ref_obs.rover_first.geometry, rover_geo,
        ref_obs.rover_first.tgd_s, false, lambda1, gp.profile, true);
    const double ref_p1_corr_b = compute_corrected_obs(
        *ref_obs.base_first.measurement, *ref_obs.base_first.geometry, base_geo,
        ref_obs.base_first.tgd_s, false, lambda1, gp.profile, true);

    const double ref_p2_corr_r = compute_corrected_obs(
        *ref_obs.rover_second.measurement, *ref_obs.rover_second.geometry, rover_geo,
        ref_obs.rover_second.tgd_s, false, lambda2, gp.profile, false);
    const double ref_p2_corr_b = compute_corrected_obs(
        *ref_obs.base_second.measurement, *ref_obs.base_second.geometry, base_geo,
        ref_obs.base_second.tgd_s, false, lambda2, gp.profile, false);

    const double ref_l1_corr_r = compute_corrected_obs(
        *ref_obs.rover_first.measurement, *ref_obs.rover_first.geometry, rover_geo,
        ref_obs.rover_first.tgd_s, true, lambda1, gp.profile, true);
    const double ref_l1_corr_b = compute_corrected_obs(
        *ref_obs.base_first.measurement, *ref_obs.base_first.geometry, base_geo,
        ref_obs.base_first.tgd_s, true, lambda1, gp.profile, true);

    const double ref_l2_corr_r = compute_corrected_obs(
        *ref_obs.rover_second.measurement, *ref_obs.rover_second.geometry, rover_geo,
        ref_obs.rover_second.tgd_s, true, lambda2, gp.profile, false);
    const double ref_l2_corr_b = compute_corrected_obs(
        *ref_obs.base_second.measurement, *ref_obs.base_second.geometry, base_geo,
        ref_obs.base_second.tgd_s, true, lambda2, gp.profile, false);

    const double l_p1_rq = ref_p1_corr_r - ref_rho_r;
    const double l_p1_bq = ref_p1_corr_b - ref_rho_b;
    const double l_p2_rq = ref_p2_corr_r - ref_rho_r;
    const double l_p2_bq = ref_p2_corr_b - ref_rho_b;
    const double l_l1_rq = ref_l1_corr_r - ref_rho_r;
    const double l_l1_bq = ref_l1_corr_b - ref_rho_b;
    const double l_l2_rq = ref_l2_corr_r - ref_rho_r;
    const double l_l2_bq = ref_l2_corr_b - ref_rho_b;

    const double u_ref_p1 =
        compute_variance(*ref_obs.rover_first.measurement, ref_obs.rover_first.geometry->elevation_rad, false, lambda1, model_cfg) +
        compute_variance(*ref_obs.base_first.measurement, ref_obs.base_first.geometry->elevation_rad, false, lambda1, model_cfg);
    const double u_ref_p2 =
        compute_variance(*ref_obs.rover_second.measurement, ref_obs.rover_second.geometry->elevation_rad, false, lambda2, model_cfg) +
        compute_variance(*ref_obs.base_second.measurement, ref_obs.base_second.geometry->elevation_rad, false, lambda2, model_cfg);
    const double u_ref_l1 =
        compute_variance(*ref_obs.rover_first.measurement, ref_obs.rover_first.geometry->elevation_rad, true, lambda1, model_cfg) +
        compute_variance(*ref_obs.base_first.measurement, ref_obs.base_first.geometry->elevation_rad, true, lambda1, model_cfg);
    const double u_ref_l2 =
        compute_variance(*ref_obs.rover_second.measurement, ref_obs.rover_second.geometry->elevation_rad, true, lambda2, model_cfg) +
        compute_variance(*ref_obs.base_second.measurement, ref_obs.base_second.geometry->elevation_rad, true, lambda2, model_cfg);

    const std::size_t d_g = gp.targets.size();
    std::vector<double> u_p1(d_g), u_p2(d_g), u_l1(d_g), u_l2(d_g);

    for (std::size_t i = 0; i < d_g; ++i) {
      const auto sat = gp.targets[i];
      const auto& tobs = sat_obs.at(sat);
      if (!tobs.rover_first.geometry->ephemeris_id.empty()) {
        eph_id_set.insert(tobs.rover_first.geometry->ephemeris_id);
      }

      const auto [sat_rho_r, sat_los_r] = eval_site_geom(
          tobs.rover_first.geometry->satellite_receive_ecef_m, rover_pos);
      const auto [sat_rho_b, sat_los_b] = eval_site_geom(
          tobs.base_first.geometry->satellite_receive_ecef_m, base_pos);

      // g_s = -los_r_s + los_r_q
      const Eigen::Vector3d g_s = -sat_los_r + ref_los_r;

      const double p1_corr_r = compute_corrected_obs(
          *tobs.rover_first.measurement, *tobs.rover_first.geometry, rover_geo,
          tobs.rover_first.tgd_s, false, lambda1, gp.profile, true);
      const double p1_corr_b = compute_corrected_obs(
          *tobs.base_first.measurement, *tobs.base_first.geometry, base_geo,
          tobs.base_first.tgd_s, false, lambda1, gp.profile, true);

      const double p2_corr_r = compute_corrected_obs(
          *tobs.rover_second.measurement, *tobs.rover_second.geometry, rover_geo,
          tobs.rover_second.tgd_s, false, lambda2, gp.profile, false);
      const double p2_corr_b = compute_corrected_obs(
          *tobs.base_second.measurement, *tobs.base_second.geometry, base_geo,
          tobs.base_second.tgd_s, false, lambda2, gp.profile, false);

      const double l1_corr_r = compute_corrected_obs(
          *tobs.rover_first.measurement, *tobs.rover_first.geometry, rover_geo,
          tobs.rover_first.tgd_s, true, lambda1, gp.profile, true);
      const double l1_corr_b = compute_corrected_obs(
          *tobs.base_first.measurement, *tobs.base_first.geometry, base_geo,
          tobs.base_first.tgd_s, true, lambda1, gp.profile, true);

      const double l2_corr_r = compute_corrected_obs(
          *tobs.rover_second.measurement, *tobs.rover_second.geometry, rover_geo,
          tobs.rover_second.tgd_s, true, lambda2, gp.profile, false);
      const double l2_corr_b = compute_corrected_obs(
          *tobs.base_second.measurement, *tobs.base_second.geometry, base_geo,
          tobs.base_second.tgd_s, true, lambda2, gp.profile, false);

      const double l_p1_r = p1_corr_r - sat_rho_r;
      const double l_p1_b = p1_corr_b - sat_rho_b;
      const double l_p2_r = p2_corr_r - sat_rho_r;
      const double l_p2_b = p2_corr_b - sat_rho_b;
      const double l_l1_r = l1_corr_r - sat_rho_r;
      const double l_l1_b = l1_corr_b - sat_rho_b;
      const double l_l2_r = l2_corr_r - sat_rho_r;
      const double l_l2_b = l2_corr_b - sat_rho_b;

      // DD(z) = (l_r_s - l_b_s) - (l_r_q - l_b_q)
      const double dd_p1 = (l_p1_r - l_p1_b) - (l_p1_rq - l_p1_bq);
      const double dd_p2 = (l_p2_r - l_p2_b) - (l_p2_rq - l_p2_bq);
      const double dd_l1 = (l_l1_r - l_l1_b) - (l_l1_rq - l_l1_bq);
      const double dd_l2 = (l_l2_r - l_l2_b) - (l_l2_rq - l_l2_bq);

      // 行偏移量
      const auto row_p1 = static_cast<Eigen::Index>(current_row_offset + i);
      const auto row_p2 = static_cast<Eigen::Index>(current_row_offset + d_g + i);
      const auto row_l1 = static_cast<Eigen::Index>(current_row_offset + 2 * d_g + i);
      const auto row_l2 = static_cast<Eigen::Index>(current_row_offset + 3 * d_g + i);

      // 1. P_first 行
      sys.residual_m(row_p1) = dd_p1;
      sys.jacobian.block<1, 3>(row_p1, 0) = g_s.transpose();

      // 2. P_second 行
      sys.residual_m(row_p2) = dd_p2;
      sys.jacobian.block<1, 3>(row_p2, 0) = g_s.transpose();

      // 3. L_first 行
      sys.jacobian.block<1, 3>(row_l1, 0) = g_s.transpose();

      // 4. L_second 行
      sys.jacobian.block<1, 3>(row_l2, 0) = g_s.transpose();

      // 模糊度列与先验 a0 扣除
      const int col_l1 = layout.ambiguity_column(sat, gp.ref_sat, gp.profile.first, gp.group);
      double a0_l1 = 0.0;
      if (col_l1 >= 0 && col_l1 < n_cols) {
        sys.jacobian(row_l1, col_l1) = lambda1;
        if (candidate_x && candidate_x->size() > col_l1) {
          a0_l1 = (*candidate_x)(col_l1);
        }
      }

      const int col_l2 = layout.ambiguity_column(sat, gp.ref_sat, gp.profile.second, gp.group);
      double a0_l2 = 0.0;
      if (col_l2 >= 0 && col_l2 < n_cols) {
        sys.jacobian(row_l2, col_l2) = lambda2;
        if (candidate_x && candidate_x->size() > col_l2) {
          a0_l2 = (*candidate_x)(col_l2);
        }
      }

      // 残余电离层列与先验 I0 扣除
      const int col_iono = layout.ionosphere_column(sat, gp.ref_sat, gp.group);
      double i0 = 0.0;
      const double gamma = ionosphere_gamma(gp.profile);
      if (col_iono >= 0 && col_iono < n_cols) {
        // P1: +1.0 * I
        sys.jacobian(row_p1, col_iono) = 1.0;
        // P2: +gamma * I
        sys.jacobian(row_p2, col_iono) = gamma;
        // L1: -1.0 * I
        sys.jacobian(row_l1, col_iono) = -1.0;
        // L2: -gamma * I
        sys.jacobian(row_l2, col_iono) = -gamma;

        if (candidate_x && candidate_x->size() > col_iono) {
          i0 = (*candidate_x)(col_iono);
        }
      }

      sys.residual_m(row_p1) = dd_p1 - i0;
      sys.residual_m(row_p2) = dd_p2 - gamma * i0;
      sys.residual_m(row_l1) = dd_l1 - lambda1 * a0_l1 + i0;
      sys.residual_m(row_l2) = dd_l2 - lambda2 * a0_l2 + gamma * i0;

      // 记录各卫星未差方差之和
      u_p1[i] = compute_variance(*tobs.rover_first.measurement, tobs.rover_first.geometry->elevation_rad, false, lambda1, model_cfg) +
                compute_variance(*tobs.base_first.measurement, tobs.base_first.geometry->elevation_rad, false, lambda1, model_cfg);
      u_p2[i] = compute_variance(*tobs.rover_second.measurement, tobs.rover_second.geometry->elevation_rad, false, lambda2, model_cfg) +
                compute_variance(*tobs.base_second.measurement, tobs.base_second.geometry->elevation_rad, false, lambda2, model_cfg);
      u_l1[i] = compute_variance(*tobs.rover_first.measurement, tobs.rover_first.geometry->elevation_rad, true, lambda1, model_cfg) +
                compute_variance(*tobs.base_first.measurement, tobs.base_first.geometry->elevation_rad, true, lambda1, model_cfg);
      u_l2[i] = compute_variance(*tobs.rover_second.measurement, tobs.rover_second.geometry->elevation_rad, true, lambda2, model_cfg) +
                compute_variance(*tobs.base_second.measurement, tobs.base_second.geometry->elevation_rad, true, lambda2, model_cfg);
    }

    // 组装每行的身份标识
    for (std::size_t i = 0; i < d_g; ++i) {
      sys.rows.push_back({gp.group, gp.profile.first, gp.targets[i], gp.ref_sat, false});
    }
    for (std::size_t i = 0; i < d_g; ++i) {
      sys.rows.push_back({gp.group, gp.profile.second, gp.targets[i], gp.ref_sat, false});
    }
    for (std::size_t i = 0; i < d_g; ++i) {
      sys.rows.push_back({gp.group, gp.profile.first, gp.targets[i], gp.ref_sat, true});
    }
    for (std::size_t i = 0; i < d_g; ++i) {
      sys.rows.push_back({gp.group, gp.profile.second, gp.targets[i], gp.ref_sat, true});
    }

    // 组装该组内部的协方差块（跨组协方差严格为 0）
    auto fill_block = [&](std::size_t row_start, const std::vector<double>& u_target, double u_ref) {
      for (std::size_t i = 0; i < d_g; ++i) {
        for (std::size_t j = 0; j < d_g; ++j) {
          const auto r_i = static_cast<Eigen::Index>(row_start + i);
          const auto r_j = static_cast<Eigen::Index>(row_start + j);
          if (i == j) {
            sys.covariance_m2(r_i, r_j) = u_target[i] + u_ref;
          } else {
            sys.covariance_m2(r_i, r_j) = u_ref;
          }
        }
      }
    };

    fill_block(current_row_offset, u_p1, u_ref_p1);
    fill_block(current_row_offset + d_g, u_p2, u_ref_p2);
    fill_block(current_row_offset + 2 * d_g, u_l1, u_ref_l1);
    fill_block(current_row_offset + 3 * d_g, u_l2, u_ref_l2);

    current_row_offset += 4 * d_g;
  }

  // 验证 R_dd 对称正定性（LLT 分解）；失败说明随机模型或行索引组装不一致。
  Eigen::LLT<Eigen::MatrixXd> llt(sys.covariance_m2);
  if (llt.info() != Eigen::Success) {
    throw estimation::NumericFailureError("Double difference covariance R_dd is not positive definite");
  }

  sys.ephemeris_ids.assign(eph_id_set.begin(), eph_id_set.end());
  return sys;
}

DdSystem build_double_difference(
    const std::vector<StationSignalRow>& geometry_rows,
    const estimation::StateLayout& layout,
    const core::Ecef& rover_pos,
    const core::Ecef& base_pos,
    const Eigen::VectorXd* candidate_x,
    const ModelConfig& model_cfg,
    core::SatelliteId reference_sat) {
  GroupReferences refs;
  if (!layout.groups.empty()) {
    for (const auto& g : layout.groups) {
      if (g.constellation == reference_sat.constellation()) {
        refs.insert_or_assign(g, reference_sat);
      }
    }
  }
  if (refs.empty()) {
    const auto prof = dual_profile(reference_sat.constellation());
    if (prof.has_value()) {
      DdGroupKey key{reference_sat.constellation(), prof->first, prof->second,
                     prof->group_bias_class};
      refs.insert_or_assign(key, reference_sat);
    }
  }
  return build_grouped_double_difference(
      geometry_rows, layout, rover_pos, base_pos, candidate_x, model_cfg, refs);
}

DdSystem build_double_difference(
    const std::vector<StationSignalRow>& geometry_rows,
    const estimation::StateLayout& layout,
    const core::Ecef& rover_pos,
    const core::Ecef& base_pos,
    const Eigen::VectorXd* candidate_x,
    const ModelConfig& model_cfg) {
  if (layout.ambiguities.empty()) {
    throw std::invalid_argument("StateLayout has no ambiguities to infer reference satellite");
  }
  return build_double_difference(
      geometry_rows, layout, rover_pos, base_pos, candidate_x, model_cfg,
      layout.ambiguities.front().reference);
}

}  // namespace rtk::models
