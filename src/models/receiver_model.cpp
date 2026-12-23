#include "rtk/models/receiver_model.hpp"
#include "rtk/core/time_system.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rtk::models {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;

core::GnssTime add_seconds(const core::GnssTime& t, double dt_s) {
  const double int_part = std::floor(dt_s);
  const double frac_part = dt_s - int_part;
  const auto sec = static_cast<std::int64_t>(int_part);
  const auto ns = static_cast<std::int64_t>(std::llround(frac_part * 1.0e9));
  return core::GnssTime(t.seconds() + sec, t.nanoseconds() + ns);
}

}  // namespace

DualFreqCode compute_dual_if_code(double p1_m, double p2_m,
                                 double sigma1_m, double sigma2_m,
                                 const DualSignalProfile& profile) {
  if (!std::isfinite(p1_m) || !std::isfinite(p2_m) ||
      !std::isfinite(sigma1_m) || !std::isfinite(sigma2_m) ||
      sigma1_m < 0.0 || sigma2_m < 0.0) {
    throw std::invalid_argument("Invalid inputs to compute_dual_if_code");
  }
  const double f1 = profile.first_hz;
  // 组合系数满足 alpha+beta=1 且 alpha/f1²+beta/f2²=0，用于消除一阶电离层项；
  // 两频噪声按相互独立的线性观测传播到组合方差。
  const double f2 = profile.second_hz;
  const double f1_sq = f1 * f1;
  const double f2_sq = f2 * f2;
  const double denom = f1_sq - f2_sq;
  if (std::abs(denom) < 1.0) {
    throw std::invalid_argument("Frequencies too close in compute_dual_if_code");
  }
  const double alpha = f1_sq / denom;
  const double beta = -f2_sq / denom;
  const double code_if = alpha * p1_m + beta * p2_m;
  const double var_if = (alpha * alpha) * (sigma1_m * sigma1_m) +
                        (beta * beta) * (sigma2_m * sigma2_m);
  return {code_if, var_if};
}

DualFreqCode compute_gps_if_code(double p1_m, double p2_m,
                                 double sigma1_m, double sigma2_m) {
  if (!std::isfinite(p1_m) || !std::isfinite(p2_m) ||
      !std::isfinite(sigma1_m) || !std::isfinite(sigma2_m) ||
      sigma1_m < 0.0 || sigma2_m < 0.0) {
    throw std::invalid_argument("Invalid inputs to compute_gps_if_code");
  }
  const double code_if = kGpsAlphaIf * p1_m + kGpsBetaIf * p2_m;
  const double var_if = (kGpsAlphaIf * kGpsAlphaIf) * (sigma1_m * sigma1_m) +
                        (kGpsBetaIf * kGpsBetaIf) * (sigma2_m * sigma2_m);
  return {code_if, var_if};
}

Geometry evaluate_geometry(const navigation::BroadcastEphemeris& eph,
                          core::GnssTime receive_tag,
                          double code_if_m,
                          const core::Ecef& receiver) {
  if (!std::isfinite(code_if_m) || code_if_m <= 0.0) {
    throw std::invalid_argument("evaluate_geometry: code_if_m must be positive and finite");
  }
  if (!std::isfinite(receiver.x()) || !std::isfinite(receiver.y()) ||
      !std::isfinite(receiver.z()) || receiver.norm() < 1000.0) {
    throw std::invalid_argument("evaluate_geometry: receiver position is invalid");
  }

  // 1. 发射时刻固定点迭代：t_tx = receive_tag - code_if_m / c - dt_sat(t_tx)。
  // 先用观测伪距给出光行程初值，再用星历钟差更新发射时刻。
  core::GnssTime t_tx = add_seconds(receive_tag, -code_if_m / kSpeedOfLight);
  navigation::SatelliteState sat_state{};
  bool converged = false;
  for (int iter = 0; iter < 10; ++iter) {
    sat_state = navigation::compute_satellite_state(eph, t_tx);
    const double dt_sat = sat_state.clock_bias_s;
    const core::GnssTime next_t_tx =
        add_seconds(receive_tag, -code_if_m / kSpeedOfLight - dt_sat);
    const double diff_s = std::abs(core::seconds_between(next_t_tx, t_tx));
    t_tx = next_t_tx;
    if (diff_s < 1.0e-9) {  // 1 ns 判定收敛
      converged = true;
      break;
    }
  }
  if (!converged) {
    throw std::runtime_error(
        "evaluate_geometry: transmission time failed to converge within 10 iterations");
  }

  // 2. 接收系卫星位置与地球自转改正（Sagnac）；采用三次几何光行时间迭代
  // 计算旋转角 Rz(-omega_e * tau)。
  const Eigen::Vector3d r_tx(sat_state.position_ecef.x,
                             sat_state.position_ecef.y,
                             sat_state.position_ecef.z);
  double tau = std::max(0.0, core::seconds_between(receive_tag, t_tx));
  Eigen::Vector3d sat_rx = r_tx;
  double range = 0.0;
  for (int j = 0; j < 3; ++j) {
    const auto rot = navigation::rotate_transmit_to_receive(
        {r_tx.x(), r_tx.y(), r_tx.z()}, tau, eph.satellite.constellation());
    sat_rx = Eigen::Vector3d(rot.x, rot.y, rot.z);
    range = (sat_rx - receiver).norm();
    tau = range / kSpeedOfLight;
  }
  if (range <= 0.0 || !std::isfinite(range)) {
    throw std::runtime_error("evaluate_geometry: calculated non-positive range");
  }

  // 3. 视线单位向量（接收机指向卫星，接收历元 ECEF）。
  const Eigen::Vector3d los = (sat_rx - receiver) / range;

  // 4. 投影到 ENU 坐标：elevation=asin(U)，azimuth=atan2(E,N)，再归一化到 [0,2pi)。
  const Eigen::Matrix3d r_ecef_to_enu = core::ecef_to_enu_rotation(receiver);
  const Eigen::Vector3d enu = r_ecef_to_enu * los;
  const double up_clamped = std::clamp(enu.z(), -1.0, 1.0);
  const double elevation = std::asin(up_clamped);
  double azimuth = std::atan2(enu.x(), enu.y());
  if (azimuth < 0.0) {
    azimuth += kTwoPi;
  }

  Geometry geom;
  geom.satellite_receive_ecef_m = sat_rx;
  geom.los_receiver_to_satellite = los;
  geom.range_m = range;
  geom.elevation_rad = elevation;
  geom.azimuth_rad = azimuth;
  geom.satellite_clock_s = sat_state.clock_bias_s;
  geom.transmit_time = t_tx;
  geom.ephemeris_id = eph.record_id;
  geom.orbit = eph.orbit;
  return geom;
}

double saastamoinen_troposphere(double lat_rad, double height_m, double elevation_rad) {
  // 计划总则与规格规定：适用范围 h in [-100, 10000] m, E >= 10 度，超限显式拒绝
  constexpr double kMinElevationRad = 10.0 * (kPi / 180.0);
  if (height_m < -100.0 || height_m > 10000.0 ||
      elevation_rad < kMinElevationRad || elevation_rad > (0.5 * kPi + 1.0e-5) ||
      std::abs(lat_rad) > 0.5 * kPi + 1.0e-5) {
    throw std::domain_error("saastamoinen_troposphere: parameters outside validity domain");
  }

  // 采用标准大气压/温度和固定相对湿度 0.7，先求天顶干、湿延迟，
  // 再按 sin(E) 映射为斜延迟；返回值单位为米。
  const double p = 1013.25 * std::pow(1.0 - 2.2557e-5 * height_m, 5.256);
  const double t_k = 288.15 - 0.0065 * height_m;
  constexpr double kRh = 0.7;
  const double t_c = t_k - 273.15;
  const double e = 6.108 * kRh * std::exp((17.15 * t_c) / (234.7 + t_c));
  const double cos_2phi = std::cos(2.0 * lat_rad);
  const double zhd =
      0.0022768 * p / (1.0 - 0.00266 * cos_2phi - 0.00028 * (height_m / 1000.0));
  const double zwd = 0.002277 * (1255.0 / t_k + 0.05) * e;
  const double sin_el = std::sin(elevation_rad);

  return (zhd + zwd) / sin_el;
}

SignalQualityAssessment assess_signal_quality(
    const decode::SignalMeasurement& meas,
    double elevation_rad,
    const ModelConfig& cfg) {
  SignalQualityAssessment result;
  result.elevation_deg = elevation_rad * (180.0 / kPi);
  result.cn0_dbhz = meas.cn0_dbhz;

  // 1. 高度角门限检测与有限性防线 (R21)
  if (!std::isfinite(elevation_rad)) {
    result.passed = false;
    result.rejection = SignalQualityRejection::LowElevation;
    return result;
  }
  const double min_el_rad = cfg.elevation_deg * (kPi / 180.0);
  if (elevation_rad < min_el_rad) {
    result.passed = false;
    result.rejection = SignalQualityRejection::LowElevation;
    return result;
  }

  // 2. 载噪比门限检测
  if (cfg.quality_profile == QualityProfile::Task1Strict) {
    // 严格质量策略：缺失/非有限一律拒绝，且必须严格 > minimum_cn0_dbhz (30 dB-Hz)
    if (!meas.cn0_dbhz.has_value()) {
      result.passed = false;
      result.rejection = SignalQualityRejection::MissingCn0;
      return result;
    }
    const double cn0 = *meas.cn0_dbhz;
    if (!std::isfinite(cn0)) {
      result.passed = false;
      result.rejection = SignalQualityRejection::NonFiniteCn0;
      return result;
    }
    if (cn0 <= cfg.minimum_cn0_dbhz) {
      result.passed = false;
      result.rejection = SignalQualityRejection::LowCn0;
      return result;
    }
  } else {
    // 通用/历史策略：缺失允许（由调用方做方差降权），非有限拒绝，低于门限拒绝
    if (meas.cn0_dbhz.has_value()) {
      const double cn0 = *meas.cn0_dbhz;
      if (!std::isfinite(cn0)) {
        result.passed = false;
        result.rejection = SignalQualityRejection::NonFiniteCn0;
        return result;
      }
      if (cn0 < cfg.minimum_cn0_dbhz) {
        result.passed = false;
        result.rejection = SignalQualityRejection::LowCn0;
        return result;
      }
    }
  }

  result.passed = true;
  result.rejection = SignalQualityRejection::None;
  return result;
}

DualSignalQualityAssessment assess_dual_signal_quality(
    const decode::SignalMeasurement& m1,
    const decode::SignalMeasurement& m2,
    double elevation_rad,
    const ModelConfig& cfg) {
  DualSignalQualityAssessment result;
  result.first = assess_signal_quality(m1, elevation_rad, cfg);
  result.second = assess_signal_quality(m2, elevation_rad, cfg);

  if (!result.first.passed) {
    result.passed = false;
    result.primary_rejection = result.first.rejection;
  } else if (!result.second.passed) {
    result.passed = false;
    result.primary_rejection = result.second.rejection;
  } else {
    result.passed = true;
    result.primary_rejection = SignalQualityRejection::None;
  }
  return result;
}

std::optional<CodeRow> build_dual_code_row(
    const navigation::BroadcastEphemeris& eph,
    core::GnssTime receive_tag,
    const decode::SignalMeasurement& m1,
    const decode::SignalMeasurement& m2,
    const core::Ecef& receiver,
    const ModelConfig& model_cfg,
    const DualSignalProfile& profile) {
  if (eph.satellite.constellation() != profile.constellation ||
      m1.satellite != eph.satellite || m2.satellite != eph.satellite) {
    return std::nullopt;
  }
  if (m1.signal != profile.first || m2.signal != profile.second) {
    return std::nullopt;
  }
  if (!m1.pseudorange_m.has_value() || !m2.pseudorange_m.has_value()) {
    return std::nullopt;
  }
  const double p1 = *m1.pseudorange_m;
  const double p2 = *m2.pseudorange_m;
  if (p1 <= 0.0 || p2 <= 0.0 || !std::isfinite(p1) || !std::isfinite(p2)) {
    return std::nullopt;
  }

  const auto init_if_code = compute_dual_if_code(p1, p2, 1.0, 1.0, profile);

  Geometry geom;
  try {
    geom = evaluate_geometry(eph, receive_tag, init_if_code.code_if_m, receiver);
  } catch (...) {
    return std::nullopt;
  }

  // 集中质量评估：高度角与双频载噪比门限过滤
  const auto quality = assess_dual_signal_quality(m1, m2, geom.elevation_rad, model_cfg);
  if (!quality.passed) {
    return std::nullopt;
  }

  const bool missing_cn0 = (!m1.cn0_dbhz.has_value() || !m2.cn0_dbhz.has_value());

  // 测距码方差计算：sigma^2 = a^2 + b^2 / sin^2(E)
  const double sin_e = std::sin(geom.elevation_rad);
  const double base_var = model_cfg.code_a_m * model_cfg.code_a_m +
                          (model_cfg.code_b_m * model_cfg.code_b_m) / (sin_e * sin_e);
  double sigma1 = std::sqrt(base_var);
  double sigma2 = std::sqrt(base_var);

  // 接收机测距标准差只可抬高下界
  if (m1.tracking.pseudorange_sigma_m.has_value() &&
      *m1.tracking.pseudorange_sigma_m > sigma1) {
    sigma1 = *m1.tracking.pseudorange_sigma_m;
  }
  if (m2.tracking.pseudorange_sigma_m.has_value() &&
      *m2.tracking.pseudorange_sigma_m > sigma2) {
    sigma2 = *m2.tracking.pseudorange_sigma_m;
  }
  if (missing_cn0) {
    sigma1 *= 2.0;
    sigma2 *= 2.0;
  }

  const auto if_code = compute_dual_if_code(p1, p2, sigma1, sigma2, profile);

  // 对流层延迟计算
  double trop = 0.0;
  if (model_cfg.troposphere == TroposphereModel::StandardSaastamoinen) {
    try {
      const auto geo = core::ecef_to_geodetic(receiver);
      trop = saastamoinen_troposphere(geo.latitude_rad, geo.height_m, geom.elevation_rad);
    } catch (...) {
      return std::nullopt;
    }
  }

  // 卫星钟与 TGD 改正：
  // 1. GPS LNAV 和 Galileo I/NAV 钟差分别对应 L1/L2 与 E1/E5b 的 IF 组合；
  // 2. BDS 广播钟参考 B3I 单频，按 BDS-SIS-ICD-B1I 规范，B1I 测距码较 B3I 滞后 TGD1，
  //    故 B1I 观测伪距含 +c*TGD1；经 IF 组合后，B1I 占权重 alpha，故 IF 观测伪距含 +alpha*c*TGD1。
  //    预测伪距中计入 +alpha * c * tgd1_s，使残差 y = obs - pred 中的硬件偏差消去。
  double tgd_correction_m = 0.0;
  if (profile.constellation == core::Constellation::BeiDou && eph.tgd1_s.has_value()) {
    const double f1 = profile.first_hz;
    const double f2 = profile.second_hz;
    const double alpha = (f1 * f1) / (f1 * f1 - f2 * f2);
    tgd_correction_m = alpha * kSpeedOfLight * (*eph.tgd1_s);
  }

  // 预测 IF 伪距：rho - c * dt_sat + tgd_correction_m + trop
  const double predicted_if =
      geom.range_m - kSpeedOfLight * geom.satellite_clock_s + tgd_correction_m + trop;

  return CodeRow(
      eph.satellite,
      if_code.code_if_m,
      predicted_if,
      if_code.variance_m2,
      Eigen::RowVector4d(-geom.los_receiver_to_satellite.x(),
                         -geom.los_receiver_to_satellite.y(),
                         -geom.los_receiver_to_satellite.z(),
                         1.0),
      geom);
}

std::optional<CodeRow> build_code_row(
    const navigation::BroadcastEphemeris& eph,
    core::GnssTime receive_tag,
    const decode::SignalMeasurement& m1,
    const decode::SignalMeasurement& m2,
    const core::Ecef& receiver,
    const ModelConfig& model_cfg) {
  const auto profile = dual_profile(core::Constellation::GPS);
  if (!profile.has_value()) return std::nullopt;
  return build_dual_code_row(eph, receive_tag, m1, m2, receiver, model_cfg, *profile);
}

std::optional<CodeRow> build_single_code_row(
    const navigation::BroadcastEphemeris& eph,
    core::GnssTime receive_tag,
    const decode::SignalMeasurement& measurement,
    const core::Ecef& receiver,
    const ModelConfig& model_cfg,
    double iono_sigma_m) {
  const auto profile = dual_profile(eph.satellite.constellation());
  if (!profile.has_value() || measurement.satellite != eph.satellite ||
      measurement.signal != profile->first ||
      !measurement.pseudorange_m.has_value() ||
      !std::isfinite(*measurement.pseudorange_m) ||
      *measurement.pseudorange_m <= 0.0 || *measurement.pseudorange_m > 1e8 ||
      !std::isfinite(iono_sigma_m) || iono_sigma_m <= 0.0 ||
      !eph.first_code_group_delay_s().has_value()) {
    return std::nullopt;
  }
  Geometry geom;
  try {
    geom = evaluate_geometry(eph, receive_tag, *measurement.pseudorange_m, receiver);
  } catch (...) {
    return std::nullopt;
  }
  if (!assess_signal_quality(measurement, geom.elevation_rad, model_cfg).passed) {
    return std::nullopt;
  }
  const double sin_e = std::sin(geom.elevation_rad);
  const double base_var = model_cfg.code_a_m * model_cfg.code_a_m +
      model_cfg.code_b_m * model_cfg.code_b_m / (sin_e * sin_e);
  double sigma = std::sqrt(base_var);
  if (measurement.tracking.pseudorange_sigma_m.has_value() &&
      *measurement.tracking.pseudorange_sigma_m > sigma) {
    sigma = *measurement.tracking.pseudorange_sigma_m;
  }
  if (!measurement.cn0_dbhz.has_value()) sigma *= 2.0;
  double trop = 0.0;
  if (model_cfg.troposphere == TroposphereModel::StandardSaastamoinen) {
    try {
      const auto geo = core::ecef_to_geodetic(receiver);
      trop = saastamoinen_troposphere(geo.latitude_rad, geo.height_m, geom.elevation_rad);
    } catch (...) {
      return std::nullopt;
    }
  }
  // 单频伪距含相对于广播钟基准的第一频群延迟。
  const double predicted = geom.range_m - kSpeedOfLight * geom.satellite_clock_s +
      kSpeedOfLight * *eph.first_code_group_delay_s() + trop;
  const double variance = sigma * sigma + iono_sigma_m * iono_sigma_m;
  return CodeRow(eph.satellite, *measurement.pseudorange_m, predicted, variance,
      Eigen::RowVector4d(-geom.los_receiver_to_satellite.x(),
                          -geom.los_receiver_to_satellite.y(),
                          -geom.los_receiver_to_satellite.z(), 1.0), geom);
}

}  // namespace rtk::models
