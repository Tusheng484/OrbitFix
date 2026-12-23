#pragma once

#include "rtk/core/satellite_id.hpp"
#include "rtk/models/signal_profile.hpp"

#include <Eigen/Core>
#include <cmath>
#include <vector>

namespace rtk::models {

/**
 * @brief 双差残余电离层参数键标识。
 *
 * 在双差模型中，电离层延迟定义为目标卫星与参考卫星、流动站与基站之间的
 * 相对双差电离层延迟（单位：米），并以该双差组第一频点（如 GPS L1、BDS B1I）
 * 为参考基准。target/reference 的方向必须与双差行身份保持一致。
 */
struct IonosphereKey {
  DdGroupKey group;
  core::SatelliteId target;
  core::SatelliteId reference;

  IonosphereKey() = default;
  IonosphereKey(DdGroupKey grp, core::SatelliteId tgt, core::SatelliteId ref)
      : group(std::move(grp)), target(tgt), reference(ref) {}

  bool operator==(const IonosphereKey& o) const noexcept {
    return group == o.group && target == o.target && reference == o.reference;
  }
  bool operator!=(const IonosphereKey& o) const noexcept {
    return !(*this == o);
  }
  bool operator<(const IonosphereKey& o) const noexcept {
    if (group != o.group) return group < o.group;
    if (target != o.target) return target < o.target;
    return reference < o.reference;
  }
};

/**
 * @brief 计算第二频点相对于第一频点的电离层色散平方比系数 gamma = (f_first / f_second)^2。
 * @param first_hz 第一频点载波频率，Hz；@param second_hz 第二频点载波频率，Hz。
 */
inline double ionosphere_gamma(double first_hz, double second_hz) noexcept {
  const double ratio = first_hz / second_hz;
  return ratio * ratio;
}

inline double ionosphere_gamma(const DualSignalProfile& profile) noexcept {
  return ionosphere_gamma(profile.first_hz, profile.second_hz);
}

/**
 * @brief 双差观测中电离层延迟对各观测量（米制）的贡献效应结构。
 *
 * 依据电离层色散物理模型：
 * 码测距延迟（伪距）：+gamma * I；载波相位超前（米制相位）：-gamma * I。
 * 其中第一频点 gamma_1 = 1.0，第二频点 gamma_2 = gamma = (f1 / f2)^2。
 */
struct IonosphereObservationEffect {
  double code_correction_first_m = 0.0;
  double phase_correction_first_m = 0.0;
  double code_correction_second_m = 0.0;
  double phase_correction_second_m = 0.0;
};

/**
 * @brief 计算指定双差电离层延迟 I（米）对双频码与载波相位的观测效应。
 * 第一频点的系数固定为 1，第二频点使用调用方提供的 gamma；函数不校验频率合法性。
 */
inline IonosphereObservationEffect compute_ionosphere_effects(
    double iono_delay_first_m, double gamma) noexcept {
  IonosphereObservationEffect eff;
  eff.code_correction_first_m = iono_delay_first_m;
  eff.phase_correction_first_m = -iono_delay_first_m;
  eff.code_correction_second_m = gamma * iono_delay_first_m;
  eff.phase_correction_second_m = -gamma * iono_delay_first_m;
  return eff;
}

/**
 * @brief 新目标卫星观测弧完整初始化时的状态与协方差构造辅助计算。
 *
 * 对目标卫星的双频载波相位模糊度与残余电离层参数联合初始化：
 * 给定先验残余电离层 I ~ N(0, P_I)，
 * 载波相位模糊度由 a_k = (DD(L_k) - DD(P_k)) / lambda_k + (2 * gamma_k / lambda_k) * I 增广导出。
 *
 * 其雅可比变换关系为：
 * [a_1, a_2, I]^T = J * [DD(P_1), DD(P_2), DD(L_1), DD(L_2), I]^T
 *
 * 从而产生解析的 Cov(a_k, I) = 2 * gamma_k * P_I / lambda_k，
 * 以及 Cov(a_1, a_2) = 4 * gamma * P_I / (lambda_1 * lambda_2)。
 * 输入方差单位为 m²，波长为 m，返回矩阵按 [a1, a2, I] 排列，
 * 其中 a 为 cycle，I 为 m；调用方需保证方差非负且波长、gamma 有限为正。
 */
struct ArcInitCovariance {
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
};

ArcInitCovariance compute_single_target_arc_init_covariance(
    double var_dd_p1, double var_dd_p2,
    double var_dd_l1, double var_dd_l2,
    double lambda1, double lambda2,
    double gamma, double variance_i);

}  // namespace rtk::models
