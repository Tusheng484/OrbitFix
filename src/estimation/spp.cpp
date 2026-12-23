#include "rtk/estimation/spp.hpp"
#include "rtk/core/time_system.hpp"
#include "rtk/estimation/weighted_ls.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/models/signal_profile.hpp"

#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <vector>

namespace rtk::estimation {

namespace {

void add_reason_unique(std::vector<Reason>& reasons, Reason r) {
  if (std::find(reasons.begin(), reasons.end(), r) == reasons.end()) {
    reasons.push_back(r);
  }
}

struct CandidateSat {
  core::SatelliteId sat;
  std::shared_ptr<const navigation::BroadcastEphemeris> eph;
  decode::SignalMeasurement m1;
  std::optional<decode::SignalMeasurement> m2;
  models::DualSignalProfile profile;

  CandidateSat(core::SatelliteId s,
               std::shared_ptr<const navigation::BroadcastEphemeris> e,
               const decode::SignalMeasurement& sig1,
               const std::optional<decode::SignalMeasurement>& sig2,
               const models::DualSignalProfile& prof)
      : sat(s), eph(std::move(e)), m1(sig1), m2(sig2), profile(prof) {}
};

}  // namespace

// 每轮迭代都从同一 resolved_seed 重新建立几何；粗差剔除后不沿用上一轮
// 位置和钟差，避免错误观测的偏差被状态吸收。
SppDetailedResult solve_spp_detailed(
    const decode::MeasurementEpoch& epoch,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const std::optional<core::Ecef>& seed) {
  SppDetailedResult detailed;
  Solution& sol = detailed.solution;
  sol.time = epoch.time;
  sol.status = SolutionStatus::Invalid;
  const bool single_code = config.estimator == engine::EstimatorType::SppSingle;
  sol.estimator = std::string(engine::to_string(config.estimator));
  sol.state_model = "epoch_position_wls";
  sol.navigation_policy = std::string(engine::to_string(config.navigation_policy));

  // 1. 种子坐标校验：seed 仅用于非线性几何展开，不携带外部协方差。
  std::optional<core::Ecef> resolved_seed;
  if (seed.has_value() && seed->allFinite() && seed->norm() > 1000.0) {
    resolved_seed = seed;
  } else if (config.base_station.has_value() &&
             config.base_station->arp_ecef_m.allFinite() &&
             config.base_station->arp_ecef_m.norm() > 1000.0) {
    resolved_seed = config.base_station->arp_ecef_m;
  }

  if (!resolved_seed.has_value()) {
    sol.reasons.push_back(Reason::SeedMissing);
    return detailed;
  }

  // 2. 按配置筛选观测，钟差列随后由实际通过质量门禁的星座决定。
  // 3. 按星座和卫星聚合两路伪距，只有双频完整观测才能形成 IF 码。
  std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                        std::optional<decode::SignalMeasurement>>>
      measurements;

  for (const auto& sig : epoch.signals) {
    const auto system = sig.satellite.constellation();
    if (!config.supports_constellation(system) &&
        !(config.systems.empty() && system == core::Constellation::GPS)) continue;
    const auto profile = models::dual_profile(system);
    if (!profile) continue;
    auto& pair = measurements[sig.satellite];
    if (sig.signal == profile->first) pair.first = sig;
    if (sig.signal == profile->second) pair.second = sig;
  }

  // 4. 筛选双频完备、伪距为正且存在可用广播星历的候选卫星。
  const auto available_before =
      (config.navigation_policy == engine::NavigationPolicy::Postprocess)
          ? core::GnssTime::from_gps_week(4000, 0)
          : epoch.time;

  std::vector<CandidateSat> candidates;
  const Reason missing_code_reason = single_code ? Reason::MissingCode : Reason::MissingDualCode;
  for (const auto& [sat, pair] : measurements) {
    const auto& m1 = pair.first;
    const auto& m2 = pair.second;
    if (!m1.has_value() || (!single_code && !m2.has_value()) ||
        !m1->pseudorange_m.has_value() ||
        (!single_code && !m2->pseudorange_m.has_value())) {
      add_reason_unique(sol.reasons, missing_code_reason);
      detailed.rejected_satellites.push_back(sat);
      detailed.rejection_reasons[sat] = missing_code_reason;
      continue;
    }

    if (!std::isfinite(*m1->pseudorange_m) || *m1->pseudorange_m <= 0.0 ||
        *m1->pseudorange_m > 1e8 ||
        (!single_code && (!std::isfinite(*m2->pseudorange_m) ||
                          *m2->pseudorange_m <= 0.0 || *m2->pseudorange_m > 1e8))) {
      add_reason_unique(sol.reasons, missing_code_reason);
      detailed.rejected_satellites.push_back(sat);
      detailed.rejection_reasons[sat] = missing_code_reason;
      continue;
    }

    const auto prof = models::dual_profile(sat.constellation());
    if (!prof.has_value()) {
      continue;
    }

    const double approx_tau_s = *m1->pseudorange_m / models::kSpeedOfLight;
    if (!std::isfinite(approx_tau_s) || approx_tau_s < 0.0 || approx_tau_s > 1.0) {
      add_reason_unique(sol.reasons, missing_code_reason);
      detailed.rejected_satellites.push_back(sat);
      detailed.rejection_reasons[sat] = missing_code_reason;
      continue;
    }
    const auto approx_tx_time = core::GnssTime(
        epoch.time.seconds(),
        epoch.time.nanoseconds() - static_cast<std::int64_t>(approx_tau_s * 1e9));
    const auto sel = store.select(
        sat, m1->signal, approx_tx_time, available_before,
        epoch.navigation_cutoff_sequence);
    if (sel.status != navigation::SelectionStatus::Selected || !sel.ephemeris) {
      add_reason_unique(sol.reasons, Reason::EphemerisUnavailable);
      detailed.rejected_satellites.push_back(sat);
      detailed.rejection_reasons[sat] = Reason::EphemerisUnavailable;
      continue;
    }

    candidates.push_back({sat, sel.ephemeris, *m1, m2, *prof});
    detailed.satellite_audit[sat] = SppSatelliteAudit{
        sel.ephemeris->orbit, single_code ? "single_code_zero_mean_iono" : "dual_if",
        sel.ephemeris->accuracy_m, std::nullopt,
        std::nullopt, std::nullopt};
    if (config.spp.exclude_bds_geo && sat.constellation() == core::Constellation::BeiDou &&
        sel.ephemeris->orbit == navigation::OrbitClass::Geo) {
      detailed.rejected_satellites.push_back(sat);
      detailed.rejection_reasons[sat] = Reason::SppGeoExcluded;
    }
  }

  auto record_fallback_diagnostics = [&](const core::Ecef& eval_pos) {
    for (const auto& cand : candidates) {
      try {
        const double p1 = *cand.m1.pseudorange_m;
        double code = p1;
        if (!single_code) {
          code = models::compute_dual_if_code(p1, *cand.m2->pseudorange_m,
                                               1.0, 1.0, cand.profile).code_if_m;
        }
        const auto geom = models::evaluate_geometry(*cand.eph, epoch.time, code, eval_pos);
        models::DualSignalQualityAssessment quality;
        if (single_code) {
          quality.first = models::assess_signal_quality(cand.m1, geom.elevation_rad, config.model);
          quality.passed = quality.first.passed;
          quality.primary_rejection = quality.first.rejection;
        } else {
          quality = models::assess_dual_signal_quality(cand.m1, *cand.m2, geom.elevation_rad, config.model);
        }
        detailed.geometries[cand.sat] = geom;
        detailed.quality_assessments[cand.sat] = quality;
        if (std::find(detailed.rejected_satellites.begin(), detailed.rejected_satellites.end(), cand.sat) ==
            detailed.rejected_satellites.end()) {
          detailed.rejected_satellites.push_back(cand.sat);
        }
        if (!quality.passed && detailed.rejection_reasons.find(cand.sat) == detailed.rejection_reasons.end()) {
          detailed.rejection_reasons[cand.sat] = Reason::QualityRejected;
        }
      } catch (...) {
      }
    }
  };

  if (candidates.size() < 4) {
    add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
    record_fallback_diagnostics(*resolved_seed);
    return detailed;
  }

  // 5. 离群值迭代排除与求解循环：每轮最多 10 次 Gauss-Newton；只有在
  // 保留足够观测自由度且总排除数未超限时才允许从 seed 重解。
  std::vector<core::SatelliteId> excluded_sats;
  constexpr std::size_t kMaxExclusions = 3;

  while (true) {
    core::Ecef pos = *resolved_seed;
    std::map<core::Constellation, double> clock_biases;
    std::map<core::Constellation, Eigen::Index> clock_columns;
    auto clock_bias = [&](core::Constellation system) {
      const auto it = clock_biases.find(system);
      return it == clock_biases.end() ? 0.0 : it->second;
    };
    bool converged = false;
    LinearFit last_fit;
    std::vector<models::CodeRow> last_rows;

    for (int iter = 0; iter < 10; ++iter) {
      std::vector<models::CodeRow> rows;
      for (const auto& cand : candidates) {
        if (config.spp.exclude_bds_geo &&
            cand.sat.constellation() == core::Constellation::BeiDou &&
            cand.eph->orbit == navigation::OrbitClass::Geo) {
          continue;
        }
        if (std::find(excluded_sats.begin(), excluded_sats.end(), cand.sat) !=
            excluded_sats.end()) {
          continue;
        }
        auto row = single_code
            ? models::build_single_code_row(*cand.eph, epoch.time, cand.m1,
                                            pos, config.model, config.spp.single_iono_sigma_m)
            : models::build_dual_code_row(*cand.eph, epoch.time, cand.m1, *cand.m2,
                                          pos, config.model, cand.profile);
        if (row.has_value()) {
          rows.push_back(*row);
        }
      }

      clock_columns.clear();
      Eigen::Index num_states = 3;
      for (const auto& row : rows) {
        if (clock_columns.try_emplace(row.satellite.constellation(), num_states).second) {
          ++num_states;
        }
      }

      if (rows.size() < static_cast<std::size_t>(num_states)) {
        add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
        record_fallback_diagnostics(*resolved_seed);
        return detailed;
      }

      const auto m = static_cast<Eigen::Index>(rows.size());
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, num_states);
      Eigen::VectorXd y(m);
      Eigen::MatrixXd R = Eigen::MatrixXd::Zero(m, m);

      for (Eigen::Index i = 0; i < m; ++i) {
        const auto& r = rows[static_cast<std::size_t>(i)];
        H.row(i).head<3>() = -r.geometry.los_receiver_to_satellite;
        const auto system = r.satellite.constellation();
        H(i, clock_columns.at(system)) = 1.0;
        y(i) = r.observed_if_m - (r.predicted_if_m + clock_bias(system));
        R(i, i) = r.variance_m2;
      }

      LinearFit fit;
      try {
        fit = weighted_ls(H, y, R);
      } catch (const RankDeficientError&) {
        add_reason_unique(sol.reasons, Reason::RankDeficient);
        record_fallback_diagnostics(*resolved_seed);
        return detailed;
      } catch (const NumericFailureError&) {
        add_reason_unique(sol.reasons, Reason::NumericFailure);
        record_fallback_diagnostics(*resolved_seed);
        return detailed;
      }

      const Eigen::Vector3d delta_p = fit.correction.head<3>();
      pos += delta_p;
      double max_clock_step = 0.0;
      for (const auto& [system, column] : clock_columns) {
        const double delta = fit.correction(column);
        clock_biases[system] += delta;
        max_clock_step = std::max(max_clock_step, std::abs(delta));
      }

      last_fit = fit;
      last_rows = std::move(rows);

      if (delta_p.norm() < 1e-4 && max_clock_step < 1e-4) {
        converged = true;
        break;
      }
    }

    if (!converged) {
      add_reason_unique(sol.reasons, Reason::NotConverged);
      record_fallback_diagnostics(*resolved_seed);
      return detailed;
    }

    // 6. 在最终线性化点按观测方差归一化残差；这里只识别最坏卫星，
    // 被剔除观测不会重新进入拟合。
    std::size_t worst_idx = 0;
    double max_abs_v = 0.0;
    for (std::size_t i = 0; i < last_rows.size(); ++i) {
      const auto& r = last_rows[i];
      const double pred_clk = clock_bias(r.satellite.constellation());
      const double r_i = r.observed_if_m - (r.predicted_if_m + pred_clk);
      const double v_i = std::abs(r_i) / std::sqrt(r.variance_m2);
      if (v_i > max_abs_v) {
        max_abs_v = v_i;
        worst_idx = i;
      }
    }

    const auto num_states = 3 + static_cast<Eigen::Index>(clock_columns.size());
    if (max_abs_v > 5.0) {
      // 必须在保持有多余观测 (剩余卫星 >= num_states 颗) 且排除总数未超标时才允许剔除重解
      if (excluded_sats.size() < kMaxExclusions &&
          (last_rows.size() - 1) >= static_cast<std::size_t>(num_states)) {
        excluded_sats.push_back(last_rows[worst_idx].satellite);
        add_reason_unique(sol.reasons, Reason::QualityRejected);
        continue;  // 重新从种子坐标解算
      }
      // 没有多余观测或超标，不能靠剔除过关，拒绝该解
      add_reason_unique(sol.reasons, Reason::QualityRejected);
      record_fallback_diagnostics(*resolved_seed);
      return detailed;
    }

    // 7. 计算未加权码 RMS、拟合自由度和位置几何 PDOP。
    const auto m = static_cast<int>(last_rows.size());
    double sum_r2 = 0.0;
    for (const auto& r : last_rows) {
      const double pred_clk = clock_bias(r.satellite.constellation());
      const double res = r.observed_if_m - (r.predicted_if_m + pred_clk);
      auto& audit = detailed.satellite_audit[r.satellite];
      audit.code_variance_m2 = r.variance_m2;
      audit.residual_m = res;
      audit.normalized_residual = res / std::sqrt(r.variance_m2);
      sum_r2 += res * res;
    }
    const double code_rms = std::sqrt(sum_r2 / static_cast<double>(m));

    // 对包含钟差/ISB 列的完整未加权 G 求几何协方差，再取位置 3×3 块的
    // 对角和计算 PDOP；钟差和 ISB 不直接计入输出因子。
    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(m, num_states);
    for (int i = 0; i < m; ++i) {
      const auto& r = last_rows[static_cast<std::size_t>(i)];
      G.row(i).head<3>() = -r.geometry.los_receiver_to_satellite;
      G(i, clock_columns.at(r.satellite.constellation())) = 1.0;
    }
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr_G(G);
    qr_G.setThreshold(1e-10);
    std::optional<double> spp_pdop;
    if (qr_G.rank() == num_states) {
      const Eigen::MatrixXd R_G = qr_G.matrixQR().topRows(num_states).triangularView<Eigen::Upper>();
      const Eigen::MatrixXd R_G_inv =
          R_G.triangularView<Eigen::Upper>().solve(Eigen::MatrixXd::Identity(num_states, num_states));
      const Eigen::MatrixXd Q = qr_G.colsPermutation() * (R_G_inv * R_G_inv.transpose()) *
                                qr_G.colsPermutation().transpose();
      const double diag_sum = Q(0, 0) + Q(1, 1) + Q(2, 2);
      if (diag_sum > 0.0) {
        spp_pdop = std::sqrt(diag_sum);
      }
    }

    sol.status = SolutionStatus::Spp;
    sol.position_ecef_m = pos;
    using System = core::Constellation;
    for (const auto system : models::kSupportedConstellations) {
      if (!clock_columns.count(system)) continue;
      if (sol.used_systems.empty()) sol.clock_bias_m = clock_bias(system);
      else sol.used_systems += ',';
      const char code = core::constellation_code(system);
      sol.used_systems += code;
      sol.system_clock_biases_m.emplace(std::string(1, code), clock_bias(system));
    }
    if (clock_columns.count(System::GPS) && clock_columns.count(System::BeiDou)) {
      sol.isb_m = clock_bias(System::BeiDou) - clock_bias(System::GPS);
    }
    sol.position_covariance_m2 = last_fit.covariance.topLeftCorner<3, 3>();
    sol.fit.rows = m;
    sol.fit.rank = last_fit.rank;
    sol.fit.dof = last_fit.dof;
    sol.fit.weighted_sse = last_fit.weighted_sse;
    if (last_fit.dof > 0) {
      sol.fit.variance_factor =
          last_fit.weighted_sse / static_cast<double>(last_fit.dof);
    }
    sol.fit.code_rms_m = code_rms;
    sol.fit.spp_pdop = spp_pdop;

    // 8. 在最终 pos 重新计算所有候选卫星 Geometry 和质量快照，区分未通过
    // 质量门禁与被迭代剔除的卫星。
    std::set<core::SatelliteId> used_set;
    for (const auto& r : last_rows) {
      used_set.insert(r.satellite);
      detailed.used_satellites.push_back(r.satellite);
    }

    for (const auto& cand : candidates) {
      const double p1 = *cand.m1.pseudorange_m;
      double code = p1;
      if (!single_code) {
        code = models::compute_dual_if_code(p1, *cand.m2->pseudorange_m,
                                             1.0, 1.0, cand.profile).code_if_m;
      }
      try {
        const auto geom = models::evaluate_geometry(*cand.eph, epoch.time, code, pos);
        models::DualSignalQualityAssessment quality;
        if (single_code) {
          quality.first = models::assess_signal_quality(cand.m1, geom.elevation_rad, config.model);
          quality.passed = quality.first.passed;
          quality.primary_rejection = quality.first.rejection;
        } else {
          quality = models::assess_dual_signal_quality(cand.m1, *cand.m2, geom.elevation_rad, config.model);
        }
        detailed.geometries[cand.sat] = geom;
        detailed.quality_assessments[cand.sat] = quality;
        const auto row = single_code
            ? models::build_single_code_row(*cand.eph, epoch.time, cand.m1,
                                            pos, config.model, config.spp.single_iono_sigma_m)
            : models::build_dual_code_row(*cand.eph, epoch.time,
                                          cand.m1, *cand.m2, pos, config.model, cand.profile);
        if (row.has_value()) {
          const double pred_clk = clock_bias(cand.sat.constellation());
          auto& audit = detailed.satellite_audit[cand.sat];
          const double residual = row->observed_if_m - (row->predicted_if_m + pred_clk);
          audit.code_variance_m2 = row->variance_m2;
          audit.residual_m = residual;
          audit.normalized_residual = residual / std::sqrt(row->variance_m2);
        }
        if (!used_set.count(cand.sat)) {
          if (std::find(detailed.rejected_satellites.begin(), detailed.rejected_satellites.end(), cand.sat) ==
              detailed.rejected_satellites.end()) {
            detailed.rejected_satellites.push_back(cand.sat);
          }
          if (std::find(excluded_sats.begin(), excluded_sats.end(), cand.sat) != excluded_sats.end()) {
            detailed.rejection_reasons[cand.sat] = Reason::QualityRejected;
          } else if (!quality.passed &&
                     detailed.rejection_reasons.find(cand.sat) == detailed.rejection_reasons.end()) {
            detailed.rejection_reasons[cand.sat] = Reason::QualityRejected;
          }
        }
      } catch (...) {
        if (!used_set.count(cand.sat)) {
          if (std::find(detailed.rejected_satellites.begin(), detailed.rejected_satellites.end(), cand.sat) ==
              detailed.rejected_satellites.end()) {
            detailed.rejected_satellites.push_back(cand.sat);
          }
        }
      }
    }

    return detailed;
  }
}

Solution solve_spp(
    const decode::MeasurementEpoch& epoch,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const std::optional<core::Ecef>& seed) {
  return solve_spp_detailed(epoch, store, config, seed).solution;
}

}  // namespace rtk::estimation
