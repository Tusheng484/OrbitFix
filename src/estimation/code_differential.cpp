#include "rtk/estimation/code_differential.hpp"
#include "rtk/core/time_system.hpp"
#include "rtk/estimation/weighted_ls.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/models/signal_profile.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace rtk::estimation {

namespace {

void add_reason_unique(std::vector<Reason>& reasons, Reason r) {
  if (std::find(reasons.begin(), reasons.end(), r) == reasons.end()) {
    reasons.push_back(r);
  }
}

struct CommonSatCandidate {
  core::SatelliteId sat;
  std::shared_ptr<const navigation::BroadcastEphemeris> eph;
  decode::SignalMeasurement base_m1;
  decode::SignalMeasurement base_m2;
  decode::SignalMeasurement rover_m1;
  decode::SignalMeasurement rover_m2;
  models::DualSignalProfile profile;
};

struct QualifiedSat {
  CommonSatCandidate cand;
  models::CodeRow base_row;
  double min_elevation_rad = 0.0;
};

struct GroupData {
  models::DualSignalProfile profile;
  std::vector<QualifiedSat> qualified;
  std::size_t ref_idx = 0;
  std::vector<std::size_t> non_ref_indices;
};

}  // namespace

Solution solve_code_differential(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const core::Ecef& rover_seed) {
  // 该解算器只估计流动站 ECEF 三维位置（m）。接收机钟差在双站差分中
  // 消去，GPS/BDS 各组分别以较高低仰角参考星构造码双差；组内相关性
  // 通过 D_g*R_u_g*D_g^T 保留，组间观测按实现假设独立。
  Solution sol;
  sol.status = SolutionStatus::Invalid;
  sol.estimator = std::string(engine::to_string(engine::EstimatorType::CodeDd));
  sol.navigation_policy = std::string(engine::to_string(config.navigation_policy));

  if (!pair.rover) {
    sol.reasons.push_back(Reason::BaseMissing);
    return sol;
  }
  sol.time = pair.rover->time;
  sol.base_dt_s = static_cast<double>(pair.rover_minus_base_ns) * 1e-9;
  sol.wait_s = static_cast<double>(pair.waited_ns) * 1e-9;

  // 1. 基站与种子坐标有效性检查
  if (!pair.base) {
    sol.reasons.push_back(Reason::BaseMissing);
    return sol;
  }

  if (!config.base_station.has_value() ||
      !config.base_station->arp_ecef_m.allFinite() ||
      config.base_station->arp_ecef_m.norm() <= 1000.0) {
    sol.reasons.push_back(Reason::BaseMissing);
    return sol;
  }
  const core::Ecef base_pos = config.base_station->arp_ecef_m;
  sol.base_coordinate_id = config.base_station->coordinate_id;

  if (!rover_seed.allFinite() || rover_seed.norm() <= 1000.0) {
    sol.reasons.push_back(Reason::SeedMissing);
    return sol;
  }

  // 2. 判定启用的卫星系统

  const auto available_before =
      (config.navigation_policy == engine::NavigationPolicy::Postprocess)
          ? core::GnssTime::from_gps_week(4000, 0)
          : pair.rover->time;

  std::vector<GroupData> groups;
  std::size_t total_dd_rows = 0;

  for (const auto constell : models::kSupportedConstellations) {
    if (!config.supports_constellation(constell) &&
        !(config.systems.empty() && constell == core::Constellation::GPS)) continue;
    const auto prof = models::dual_profile(constell);
    if (!prof.has_value()) continue;

    // 提取该星座在基站的双频伪距；map 的键保证同一卫星两频可配对。
    std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                          std::optional<decode::SignalMeasurement>>>
        base_sigs;
    for (const auto& sig : pair.base->signals) {
      if (sig.satellite.constellation() != constell) continue;
      auto& p = base_sigs[sig.satellite];
      if (sig.signal == prof->first) {
        p.first = sig;
      } else if (sig.signal == prof->second) {
        p.second = sig;
      }
    }

    // 提取流动站对应双频伪距，后续只保留两站都能配对的卫星。
    std::map<core::SatelliteId, std::pair<std::optional<decode::SignalMeasurement>,
                                          std::optional<decode::SignalMeasurement>>>
        rover_sigs;
    for (const auto& sig : pair.rover->signals) {
      if (sig.satellite.constellation() != constell) continue;
      auto& p = rover_sigs[sig.satellite];
      if (sig.signal == prof->first) {
        p.first = sig;
      } else if (sig.signal == prof->second) {
        p.second = sig;
      }
    }

    // 筛选两站双频完备、伪距为正且能用同一星历版本计算几何的卫星。
    std::vector<CommonSatCandidate> common_cands;
    for (const auto& [sat, r_pair] : rover_sigs) {
      const auto bit = base_sigs.find(sat);
      if (bit == base_sigs.end()) continue;

      const auto& b_pair = bit->second;
      const auto& b_m1 = b_pair.first;
      const auto& b_m2 = b_pair.second;
      const auto& r_m1 = r_pair.first;
      const auto& r_m2 = r_pair.second;

      if (!b_m1.has_value() || !b_m2.has_value() ||
          !r_m1.has_value() || !r_m2.has_value() ||
          !b_m1->pseudorange_m.has_value() || !b_m2->pseudorange_m.has_value() ||
          !r_m1->pseudorange_m.has_value() || !r_m2->pseudorange_m.has_value()) {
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

      common_cands.push_back({sat, sel.ephemeris, *b_m1, *b_m2, *r_m1, *r_m2, *prof});
    }

    // 以基站已知坐标和 rover_seed 分别建立 CodeRow；任一端几何无效即跳过。
    std::vector<QualifiedSat> qualified;
    for (const auto& cand : common_cands) {
      auto b_row = models::build_dual_code_row(
          *cand.eph, pair.base->time, cand.base_m1, cand.base_m2, base_pos, config.model, *prof);
      if (!b_row.has_value()) continue;

      auto r_row = models::build_dual_code_row(
          *cand.eph, pair.rover->time, cand.rover_m1, cand.rover_m2, rover_seed, config.model, *prof);
      if (!r_row.has_value()) continue;

      const double min_el = std::min(b_row->geometry.elevation_rad, r_row->geometry.elevation_rad);
      qualified.push_back({cand, *b_row, min_el});
    }

    // 组内至少需要 1 颗参考星和 1 颗目标星才能产生双差。
    if (qualified.size() < 2) {
      continue;
    }

    // 参考星按两站较低仰角最大原则选择；仰角相同按 PRN 升序稳定打破平局。
    std::size_t ref_idx = 0;
    for (std::size_t i = 1; i < qualified.size(); ++i) {
      const double diff = qualified[i].min_elevation_rad - qualified[ref_idx].min_elevation_rad;
      if (std::abs(diff) > 1e-12) {
        if (diff > 0.0) {
          ref_idx = i;
        }
      } else if (qualified[i].cand.sat.prn() < qualified[ref_idx].cand.sat.prn()) {
        ref_idx = i;
      }
    }

    std::vector<std::size_t> non_refs;
    for (std::size_t i = 0; i < qualified.size(); ++i) {
      if (i != ref_idx) {
        non_refs.push_back(i);
      }
    }

    total_dd_rows += non_refs.size();
    groups.push_back({*prof, std::move(qualified), ref_idx, std::move(non_refs)});
  }

  // 解算 3 维位置至少需要 3 个双差行；为保证至少 1 个多余自由度，要求 M >= 4
  if (total_dd_rows < 4) {
    add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
    return sol;
  }

  // 3. 高斯-牛顿迭代求解流动站位置；双站差分已消除接收机钟差，因此
  // H 只有 ECEF 三列，位置改正量单位为 m。
  core::Ecef pos = rover_seed;
  bool converged = false;
  LinearFit last_fit;
  Eigen::VectorXd last_y;

  const auto M_total = static_cast<Eigen::Index>(total_dd_rows);

  for (int iter = 0; iter < 10; ++iter) {
    Eigen::MatrixXd H(M_total, 3);
    Eigen::VectorXd y(M_total);
    Eigen::MatrixXd R_dd = Eigen::MatrixXd::Zero(M_total, M_total);

    Eigen::Index row_offset = 0;
    bool all_valid = true;

    for (const auto& g : groups) {
      const auto K_g = g.qualified.size();
      const auto M_g = g.non_ref_indices.size();

      // 重新计算该组流动站在当前 pos 下的 CodeRow
      std::vector<models::CodeRow> rover_rows(K_g, g.qualified[0].base_row);
      for (std::size_t i = 0; i < K_g; ++i) {
        auto r_row = models::build_dual_code_row(
            *g.qualified[i].cand.eph, pair.rover->time,
            g.qualified[i].cand.rover_m1, g.qualified[i].cand.rover_m2,
            pos, config.model, g.profile);
        if (!r_row.has_value()) {
          all_valid = false;
          break;
        }
        rover_rows[i] = *r_row;
      }
      if (!all_valid) break;

      const auto& ref_rover = rover_rows[g.ref_idx];
      const auto& ref_base = g.qualified[g.ref_idx].base_row;
      const double l_r_q = ref_rover.observed_if_m - ref_rover.predicted_if_m;
      const double l_b_q = ref_base.observed_if_m - ref_base.predicted_if_m;

      for (std::size_t i = 0; i < M_g; ++i) {
        const std::size_t s = g.non_ref_indices[i];
        const auto& s_rover = rover_rows[s];
        const auto& s_base = g.qualified[s].base_row;

      // H = -los_rover_s + los_rover_q，表示目标星相对参考星的几何导数。
        H.row(row_offset + static_cast<Eigen::Index>(i)) =
            s_rover.jacobian.head<3>() - ref_rover.jacobian.head<3>();

      // y = DD(observed-predicted)；该残差定义与 H 的线性化方向一致。
        const double l_r_s = s_rover.observed_if_m - s_rover.predicted_if_m;
        const double l_b_s = s_base.observed_if_m - s_base.predicted_if_m;
        y(row_offset + static_cast<Eigen::Index>(i)) = (l_r_s - l_b_s) - (l_r_q - l_b_q);
      }

      // D_g 为 M_g×(2K_g)，每个卫星有 rover/base 两个未差观测列；R_u_g
      // 按观测行方差填充，当前实现不向未差观测引入跨卫星相关。
      Eigen::MatrixXd D_g = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(M_g),
                                                  static_cast<Eigen::Index>(2 * K_g));
      Eigen::MatrixXd R_u_g = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(2 * K_g),
                                                    static_cast<Eigen::Index>(2 * K_g));

      for (std::size_t k = 0; k < K_g; ++k) {
        R_u_g(static_cast<Eigen::Index>(2 * k), static_cast<Eigen::Index>(2 * k)) =
            rover_rows[k].variance_m2;
        R_u_g(static_cast<Eigen::Index>(2 * k + 1), static_cast<Eigen::Index>(2 * k + 1)) =
            g.qualified[k].base_row.variance_m2;
      }

      for (std::size_t i = 0; i < M_g; ++i) {
        const std::size_t s = g.non_ref_indices[i];
        const auto r_i = static_cast<Eigen::Index>(i);
        D_g(r_i, static_cast<Eigen::Index>(2 * s)) = 1.0;            // + 流动站目标星
        D_g(r_i, static_cast<Eigen::Index>(2 * s + 1)) = -1.0;       // - 基站目标星
        D_g(r_i, static_cast<Eigen::Index>(2 * g.ref_idx)) = -1.0;    // - 流动站参考星
        D_g(r_i, static_cast<Eigen::Index>(2 * g.ref_idx + 1)) = 1.0;// + 基站参考星
      }

      // R_dd_g=D_g*R_u_g*D_g^T 保留同组共享参考星造成的非对角相关；
      // 写入全局对应对角块，组间块保持 0（当前组间独立性假设）。
      const Eigen::MatrixXd R_dd_g = D_g * R_u_g * D_g.transpose();
      R_dd.block(row_offset, row_offset, static_cast<Eigen::Index>(M_g), static_cast<Eigen::Index>(M_g)) =
          R_dd_g;

      row_offset += static_cast<Eigen::Index>(M_g);
    }

    if (!all_valid) {
      add_reason_unique(sol.reasons, Reason::InsufficientGeometry);
      return sol;
    }

    LinearFit fit;
    try {
      fit = weighted_ls(H, y, R_dd);
    } catch (const RankDeficientError&) {
      add_reason_unique(sol.reasons, Reason::RankDeficient);
      return sol;
    } catch (const NumericFailureError&) {
      add_reason_unique(sol.reasons, Reason::NumericFailure);
      return sol;
    }

    const Eigen::Vector3d delta_p = fit.correction;
    pos += delta_p;
    last_fit = fit;
    last_y = y;

    if (delta_p.norm() < 1e-4) {
      converged = true;
      break;
    }
  }

  if (!converged) {
    add_reason_unique(sol.reasons, Reason::NotConverged);
    return sol;
  }

  // 4. 组装成功解
  sol.status = SolutionStatus::Dgnss;
  sol.position_ecef_m = pos;
  sol.position_covariance_m2 = last_fit.covariance;
  sol.fit.rows = static_cast<int>(M_total);
  sol.fit.rank = last_fit.rank;
  sol.fit.dof = last_fit.dof;
  sol.fit.weighted_sse = last_fit.weighted_sse;
  if (last_fit.dof > 0) {
    sol.fit.variance_factor = last_fit.weighted_sse / static_cast<double>(last_fit.dof);
  }
  sol.fit.code_rms_m = std::sqrt(last_y.squaredNorm() / static_cast<double>(M_total));

  return sol;
}

}  // namespace rtk::estimation
