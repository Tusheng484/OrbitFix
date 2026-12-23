#include "rtk/navigation/satellite_state.hpp"

#include "rtk/core/time_system.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <stdexcept>

namespace rtk::navigation {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kMuGps = 3.986005e14;
constexpr double kMuBds = 3.986004418e14;
// Galileo OS SIS ICD, broadcast ephemeris constants.
constexpr double kMuGalileo = 3.986004418e14;
constexpr double kOmegaGalileo = 7.2921151467e-5;
constexpr double kOmegaGps = 7.2921151467e-5;
constexpr double kOmegaBds = 7.2921150e-5;
constexpr double kSpeedOfLight = 299792458.0;
constexpr double kGpsDefaultHalfSpan = 7200.0;
constexpr double kBdsDefaultHalfSpan = 3600.0;
constexpr double kGalileoDefaultHalfSpan = 14400.0;
constexpr double kGeoTilt = 5.0 * kPi / 180.0;
constexpr int kKeplerMaxIterations = 30;
constexpr double kKeplerTolerance = 1.0e-13;
constexpr double kMinimumDenominator = 1.0e-14;

[[nodiscard]] bool finite(const double value) noexcept {
  return std::isfinite(value);
}

void require_finite(const double value, const char* name) {
  if (!finite(value)) {
    throw std::invalid_argument(std::string("Non-finite ephemeris parameter: ") + name);
  }
}

void require_range(const double value, const double lower, const double upper,
                   const char* name) {
  require_finite(value, name);
  if (value < lower || value > upper) {
    throw std::invalid_argument(std::string("Out-of-range ephemeris parameter: ") + name);
  }
}

[[nodiscard]] double wrap_angle(const double angle) noexcept {
  return std::remainder(angle, kTwoPi);
}

[[nodiscard]] double bdt_sow(const core::GnssTime& time) {
  // BDS 广播参数使用 BDT 周内秒；内部连续 GPST 到 BDT 的纪元偏移由转换函数处理。
  const auto bdt = core::to_bdt_week(time);
  return static_cast<double>(bdt.seconds_of_week) +
         static_cast<double>(bdt.nanoseconds) * 1.0e-9;
}

[[nodiscard]] double gps_sow(const core::GnssTime& time) {
  const auto gps = time.to_gps_week();
  return static_cast<double>(gps.seconds_of_week) +
         static_cast<double>(gps.nanoseconds) * 1.0e-9;
}

void solve_kepler(const double mean_anomaly, const double eccentricity,
                  double& eccentric_anomaly) {
  // 仅约化角度参数，以保持对旧记录的收敛性；这些记录的完整 GPST tk
  // 可能跨越数周，但时间差本身绝不按周折返。
  const double reduced_mean_anomaly = wrap_angle(mean_anomaly);
  // 牛顿迭代求 E - e*sin(E) = M，初值取约化后的平近点角。
  eccentric_anomaly = reduced_mean_anomaly;
  for (int iteration = 0; iteration < kKeplerMaxIterations; ++iteration) {
    const double sin_e = std::sin(eccentric_anomaly);
    const double cos_e = std::cos(eccentric_anomaly);
    const double denominator = 1.0 - eccentricity * cos_e;
    if (!(denominator > kMinimumDenominator)) {
      throw std::runtime_error("Kepler equation has a singular derivative");
    }
    const double correction =
        (eccentric_anomaly - eccentricity * sin_e - reduced_mean_anomaly) /
        denominator;
    eccentric_anomaly -= correction;
    if (std::abs(correction) <= kKeplerTolerance) return;
  }
  throw std::runtime_error("Kepler equation did not converge");
}

struct OrbitalPlaneState {
  double x = 0.0;
  double y = 0.0;
  double x_dot = 0.0;
  double y_dot = 0.0;
  double inclination = 0.0;
  double inclination_dot = 0.0;
  double eccentric_anomaly = 0.0;
  double eccentric_anomaly_dot = 0.0;
};

OrbitalPlaneState compute_orbital_plane(const BroadcastEphemeris& eph,
                                        const double tk, const double mu) {
  // 先推进平近点角，再施加纬度幅角、半径和倾角谐波改正；tk 单位秒，
  // 输出轨道平面位置/速度单位分别为米和米/秒。
  const double semi_major_axis = eph.sqrt_a_m_sqrt * eph.sqrt_a_m_sqrt;
  const double n0 = std::sqrt(mu / (semi_major_axis * semi_major_axis *
                                    semi_major_axis));
  const double mean_motion = n0 + eph.delta_mean_motion_rad_s;
  if (!(mean_motion > 0.0) || !finite(mean_motion)) {
    throw std::invalid_argument("Broadcast mean motion must be positive");
  }
  const double mean_anomaly =
      eph.mean_anomaly_rad + mean_motion * tk;
  double eccentric_anomaly = 0.0;
  solve_kepler(mean_anomaly, eph.eccentricity, eccentric_anomaly);

  const double sin_e = std::sin(eccentric_anomaly);
  const double cos_e = std::cos(eccentric_anomaly);
  const double denominator = 1.0 - eph.eccentricity * cos_e;
  if (!(denominator > kMinimumDenominator)) {
    throw std::runtime_error("Broadcast orbital denominator is singular");
  }
  const double eccentric_anomaly_dot = mean_motion / denominator;
  const double one_minus_e2 =
      1.0 - eph.eccentricity * eph.eccentricity;
  const double true_anomaly_dot =
      std::sqrt(one_minus_e2) * eccentric_anomaly_dot / denominator;
  const double true_anomaly =
      std::atan2(std::sqrt(one_minus_e2) * sin_e, cos_e - eph.eccentricity);
  const double phi = true_anomaly + eph.argument_of_perigee_rad;
  const double two_phi = 2.0 * phi;
  const double sin_two_phi = std::sin(two_phi);
  const double cos_two_phi = std::cos(two_phi);
  const double harmonic_u = eph.cus_rad * sin_two_phi +
                            eph.cuc_rad * cos_two_phi;
  const double harmonic_r = eph.crs_m * sin_two_phi +
                            eph.crc_m * cos_two_phi;
  const double harmonic_i = eph.cis_rad * sin_two_phi +
                            eph.cic_rad * cos_two_phi;
  const double harmonic_u_dot =
      2.0 * (eph.cus_rad * cos_two_phi - eph.cuc_rad * sin_two_phi) *
      true_anomaly_dot;
  const double harmonic_r_dot =
      2.0 * (eph.crs_m * cos_two_phi - eph.crc_m * sin_two_phi) *
      true_anomaly_dot;
  const double harmonic_i_dot =
      2.0 * (eph.cis_rad * cos_two_phi - eph.cic_rad * sin_two_phi) *
      true_anomaly_dot;
  const double argument = phi + harmonic_u;
  const double argument_dot = true_anomaly_dot + harmonic_u_dot;
  const double radius = semi_major_axis * denominator + harmonic_r;
  const double radius_dot = semi_major_axis * eph.eccentricity * sin_e *
                            eccentric_anomaly_dot + harmonic_r_dot;
  const double inclination = eph.inclination_rad +
                             eph.inclination_rate_rad_s * tk + harmonic_i;
  const double inclination_dot = eph.inclination_rate_rad_s + harmonic_i_dot;
  const double sin_u = std::sin(argument);
  const double cos_u = std::cos(argument);

  OrbitalPlaneState result;
  result.x = radius * cos_u;
  result.y = radius * sin_u;
  result.x_dot = radius_dot * cos_u - radius * sin_u * argument_dot;
  result.y_dot = radius_dot * sin_u + radius * cos_u * argument_dot;
  result.inclination = inclination;
  result.inclination_dot = inclination_dot;
  result.eccentric_anomaly = eccentric_anomaly;
  result.eccentric_anomaly_dot = eccentric_anomaly_dot;
  return result;
}

void rotate_orbital_plane(const OrbitalPlaneState& orbital,
                          const double omega, const double omega_dot,
                          EcefVector& position, EcefVector& velocity) {
  // 将轨道平面状态旋转到地固笛卡尔坐标，并对升交点/倾角旋转求导得到速度。
  const double sin_o = std::sin(omega);
  const double cos_o = std::cos(omega);
  const double sin_i = std::sin(orbital.inclination);
  const double cos_i = std::cos(orbital.inclination);
  position.x = orbital.x * cos_o - orbital.y * cos_i * sin_o;
  position.y = orbital.x * sin_o + orbital.y * cos_i * cos_o;
  position.z = orbital.y * sin_i;
  velocity.x = orbital.x_dot * cos_o - orbital.x * sin_o * omega_dot -
               orbital.y_dot * cos_i * sin_o +
               orbital.y * sin_i * orbital.inclination_dot * sin_o -
               orbital.y * cos_i * cos_o * omega_dot;
  velocity.y = orbital.x_dot * sin_o + orbital.x * cos_o * omega_dot +
               orbital.y_dot * cos_i * cos_o -
               orbital.y * sin_i * orbital.inclination_dot * cos_o -
               orbital.y * cos_i * sin_o * omega_dot;
  velocity.z = orbital.y_dot * sin_i +
               orbital.y * cos_i * orbital.inclination_dot;
}

void rotate_bds_geo(const OrbitalPlaneState& orbital, const double omega,
                    const double omega_dot, const double tk,
                    EcefVector& position, EcefVector& velocity) {
  // BDS GEO 先应用轨道平面旋转和 5° 倾斜，再按 BDS 自转角处理地固经度。
  EcefVector geocentric_position;
  EcefVector geocentric_velocity;
  rotate_orbital_plane(orbital, omega, omega_dot, geocentric_position,
                       geocentric_velocity);
  const double sin_tilt = std::sin(kGeoTilt);
  const double cos_tilt = std::cos(kGeoTilt);
  const double x = geocentric_position.x;
  // ICD/RTKLIB 的 BDS GEO 表达式使用 SIN_5 = sin(-5 deg)，即在该中间
  // 坐标系中使用 Rx(+5 deg)。
  const double y = geocentric_position.y * cos_tilt -
                   geocentric_position.z * sin_tilt;
  const double z = geocentric_position.y * sin_tilt +
                   geocentric_position.z * cos_tilt;
  const double x_dot = geocentric_velocity.x;
  const double y_dot = geocentric_velocity.y * cos_tilt -
                       geocentric_velocity.z * sin_tilt;
  const double z_dot = geocentric_velocity.y * sin_tilt +
                       geocentric_velocity.z * cos_tilt;
  const double theta = kOmegaBds * tk;
  const double sin_theta = std::sin(theta);
  const double cos_theta = std::cos(theta);
  position.x = x * cos_theta + y * sin_theta;
  position.y = -x * sin_theta + y * cos_theta;
  position.z = z;
  velocity.x = x_dot * cos_theta - x * sin_theta * kOmegaBds +
               y_dot * sin_theta + y * cos_theta * kOmegaBds;
  velocity.y = -x_dot * sin_theta - x * cos_theta * kOmegaBds +
               y_dot * cos_theta - y * sin_theta * kOmegaBds;
  velocity.z = z_dot;
}

}  // 匿名命名空间

double ephemeris_half_span_s(const BroadcastEphemeris& ephemeris) {
  const bool gps = ephemeris.message == NavigationMessage::GpsLnav;
  const bool bds = ephemeris.message == NavigationMessage::BdsD1 ||
                   ephemeris.message == NavigationMessage::BdsD2;
  const bool galileo = ephemeris.message == NavigationMessage::GalileoInav;
  if (!gps && !bds && !galileo) {
    throw std::invalid_argument("Unsupported navigation message");
  }
  const double default_span = galileo ? kGalileoDefaultHalfSpan
                                      : gps ? kGpsDefaultHalfSpan : kBdsDefaultHalfSpan;
  if (!ephemeris.fit_interval_s.has_value()) return default_span;
  const double full_span = *ephemeris.fit_interval_s;
  require_finite(full_span, "fit_interval_s");
  // 广播拟合区间表示完整宽度。大于一周的值几乎可以确定是单位或解码错误，
  // 不能作为有效的轨道拟合区间。
  if (!(full_span > 0.0) || full_span > 604800.0) {
    throw std::invalid_argument("fit_interval_s must be in (0, 604800]");
  }
  return 0.5 * full_span;
}

void validate_ephemeris(const BroadcastEphemeris& ephemeris) {
  const auto constellation = ephemeris.satellite.constellation();
  const bool is_gps_message = ephemeris.message == NavigationMessage::GpsLnav;
  const bool is_bds_message = ephemeris.message == NavigationMessage::BdsD1 ||
                              ephemeris.message == NavigationMessage::BdsD2;
  const bool is_galileo_message = ephemeris.message == NavigationMessage::GalileoInav;
  if ((is_galileo_message && constellation != core::Constellation::Galileo) ||
      (is_gps_message && constellation != core::Constellation::GPS) ||
      (is_bds_message && constellation != core::Constellation::BeiDou) ||
      (!is_gps_message && !is_bds_message && !is_galileo_message)) {
    throw std::invalid_argument("Navigation message and constellation disagree");
  }
  if (is_gps_message && ephemeris.orbit != OrbitClass::Meo) {
    throw std::invalid_argument("GPS LNAV requires explicit MEO orbit class");
  }
  if (is_galileo_message && ephemeris.orbit != OrbitClass::Meo) {
    throw std::invalid_argument("Galileo I/NAV requires MEO orbit class");
  }
  const bool valid_orbit = ephemeris.orbit == OrbitClass::Meo ||
                           ephemeris.orbit == OrbitClass::Igso ||
                           ephemeris.orbit == OrbitClass::Geo;
  if (!valid_orbit) {
    throw std::invalid_argument("Unsupported orbit class");
  }
  if (ephemeris.message == NavigationMessage::BdsD1 &&
      ephemeris.orbit == OrbitClass::Geo) {
    throw std::invalid_argument("BDS D1 does not carry GEO orbit metadata");
  }
  if (ephemeris.message == NavigationMessage::BdsD2 &&
      ephemeris.orbit != OrbitClass::Geo) {
    throw std::invalid_argument("BDS D2 requires explicit GEO orbit class");
  }
  const auto prn = ephemeris.satellite.prn();
  if ((constellation == core::Constellation::GPS && prn > 32) ||
      (constellation == core::Constellation::BeiDou && prn > 63) ||
      (constellation == core::Constellation::Galileo && prn > 36)) {
    throw std::invalid_argument("Satellite PRN is outside supported broadcast range");
  }
  for (const auto& signal : ephemeris.supported_signals) {
    if (signal.constellation() != constellation) {
      throw std::invalid_argument("Ephemeris signal belongs to another constellation");
    }
  }

  validate_ephemeris_parameters(ephemeris);
  (void)ephemeris_half_span_s(ephemeris);
}

void validate_ephemeris_parameters(const BroadcastEphemeris& ephemeris) {
  require_range(ephemeris.sqrt_a_m_sqrt, 1000.0, 20000.0, "sqrt_a_m_sqrt");
  require_range(ephemeris.eccentricity, 0.0, 0.999999999999, "eccentricity");
  require_range(ephemeris.inclination_rad, -kTwoPi, kTwoPi, "inclination_rad");
  require_range(ephemeris.inclination_rate_rad_s, -1.0, 1.0,
                "inclination_rate_rad_s");
  require_range(ephemeris.ascending_node_rad, -1.0e6, 1.0e6,
                "ascending_node_rad");
  require_range(ephemeris.ascending_node_rate_rad_s, -1.0, 1.0,
                "ascending_node_rate_rad_s");
  require_range(ephemeris.argument_of_perigee_rad, -1.0e6, 1.0e6,
                "argument_of_perigee_rad");
  require_range(ephemeris.mean_anomaly_rad, -1.0e6, 1.0e6,
                "mean_anomaly_rad");
  require_range(ephemeris.delta_mean_motion_rad_s, -0.01, 0.01,
                "delta_mean_motion_rad_s");
  // 这里的边界有意宽于 ICD 编码字段的范围，但会拒绝单位错误
  // （例如将厘米数据按米传入）。
  require_range(ephemeris.cuc_rad, -1.0, 1.0, "cuc_rad");
  require_range(ephemeris.cus_rad, -1.0, 1.0, "cus_rad");
  require_range(ephemeris.crc_m, -1.0e8, 1.0e8, "crc_m");
  require_range(ephemeris.crs_m, -1.0e8, 1.0e8, "crs_m");
  require_range(ephemeris.cic_rad, -1.0, 1.0, "cic_rad");
  require_range(ephemeris.cis_rad, -1.0, 1.0, "cis_rad");
  require_range(ephemeris.af0_s, -1.0, 1.0, "af0_s");
  require_range(ephemeris.af1_s_s, -1.0, 1.0, "af1_s_s");
  require_range(ephemeris.af2_s_s2, -1.0, 1.0, "af2_s_s2");
  if (ephemeris.accuracy_m.has_value()) {
    require_finite(*ephemeris.accuracy_m, "accuracy_m");
    if (!(*ephemeris.accuracy_m > 0.0)) {
      throw std::invalid_argument("accuracy_m must be positive");
    }
  }
  if (ephemeris.tgd1_s.has_value()) require_finite(*ephemeris.tgd1_s, "tgd1_s");
  if (ephemeris.tgd2_s.has_value()) require_finite(*ephemeris.tgd2_s, "tgd2_s");
}

SatelliteState compute_satellite_state(const BroadcastEphemeris& ephemeris,
                                        const core::GnssTime& transmit_time) {
  // 传播入口统一执行字段校验、健康检查和轨道/钟差拟合区间检查，成功后才返回完整状态。
  validate_ephemeris(ephemeris);
  if (ephemeris.health != Health::Healthy) {
    throw std::runtime_error("Broadcast ephemeris is not healthy");
  }
  // tk、dt 均为连续 GPST 时间差，不进行周折返；系统原生周内秒仅在升交点方程中使用。
  const double tk = core::seconds_between(transmit_time, ephemeris.toe);
  if (!finite(tk) || std::abs(tk) > ephemeris_half_span_s(ephemeris)) {
    throw std::runtime_error("Broadcast ephemeris is expired at epoch");
  }
  const double dt = core::seconds_between(transmit_time, ephemeris.toc);
  if (!finite(dt) || std::abs(dt) > ephemeris_half_span_s(ephemeris)) {
    throw std::runtime_error("Broadcast clock parameters are expired at epoch");
  }
  const bool gps = ephemeris.message == NavigationMessage::GpsLnav;
  const bool galileo = ephemeris.message == NavigationMessage::GalileoInav;
  const double mu = galileo ? kMuGalileo : gps ? kMuGps : kMuBds;
  const double omega_e = galileo ? kOmegaGalileo : gps ? kOmegaGps : kOmegaBds;
  const OrbitalPlaneState orbital = compute_orbital_plane(ephemeris, tk, mu);
  // F 根据所选系统的引力参数计算。常见的 GPS 常数经过舍入，不能复用于 BDS。
  const double relativity_f = -2.0 * std::sqrt(mu) /
                              (kSpeedOfLight * kSpeedOfLight);
  // 相对论钟差和钟漂导数使用与星座一致的引力参数，结果单位分别为秒和秒/秒。
  const double relativity = relativity_f * ephemeris.eccentricity *
                            ephemeris.sqrt_a_m_sqrt *
                            std::sin(orbital.eccentric_anomaly);
  const double relativity_dot = relativity_f * ephemeris.eccentricity *
                                ephemeris.sqrt_a_m_sqrt *
                                std::cos(orbital.eccentric_anomaly) *
                                orbital.eccentric_anomaly_dot;
  SatelliteState result;
  result.clock_bias_s = ephemeris.af0_s + ephemeris.af1_s_s * dt +
                        ephemeris.af2_s_s2 * dt * dt + relativity;
  result.clock_drift_s_s = ephemeris.af1_s_s + 2.0 * ephemeris.af2_s_s2 * dt +
                           relativity_dot;

  // 升交点方程使用卫星系统原生的周内秒项，而上面的 tk 仍保持不折返的
  // 连续 GPST 时间差。
  const double toe_sow = (gps || galileo) ? gps_sow(ephemeris.toe) : bdt_sow(ephemeris.toe);
  const bool geo = ephemeris.orbit == OrbitClass::Geo;
  // MEO/IGSO 与 GEO 使用不同的升交点表达式；Omega0 是广播参考历元的经度项。
  const double omega = ephemeris.ascending_node_rad +
                       (ephemeris.ascending_node_rate_rad_s - omega_e) * tk -
                       omega_e * toe_sow;
  const double omega_dot = ephemeris.ascending_node_rate_rad_s - omega_e;
  if (!geo) {
    rotate_orbital_plane(orbital, omega, omega_dot, result.position_ecef,
                         result.velocity_ecef);
  } else {
    const double geo_omega = ephemeris.ascending_node_rad +
                             ephemeris.ascending_node_rate_rad_s * tk -
                             omega_e * toe_sow;
    rotate_bds_geo(orbital, geo_omega,
                   ephemeris.ascending_node_rate_rad_s, tk,
                   result.position_ecef, result.velocity_ecef);
  }
  const auto finite_vector = [](const EcefVector& value) {
    return finite(value.x) && finite(value.y) && finite(value.z);
  };
  if (!finite_vector(result.position_ecef) ||
      !finite_vector(result.velocity_ecef) || !finite(result.clock_bias_s) ||
      !finite(result.clock_drift_s_s)) {
    throw std::runtime_error("Broadcast state computation produced non-finite output");
  }
  return result;
}

void compute_satellite_state(const BroadcastEphemeris& ephemeris,
                             const core::GnssTime& transmit_time,
                             SatelliteState& state) {
  const SatelliteState computed = compute_satellite_state(ephemeris, transmit_time);
  state = computed;
}

EcefVector rotate_transmit_to_receive(const EcefVector& position_ecef,
                                      const double flight_time_s,
                                      const core::Constellation system) {
  if (!finite(flight_time_s) || flight_time_s < 0.0) {
    throw std::invalid_argument("Signal flight time must be finite and non-negative");
  }
  if (!finite(position_ecef.x) || !finite(position_ecef.y) ||
      !finite(position_ecef.z)) {
    throw std::invalid_argument("ECEF position must be finite");
  }
  const double omega_e = system == core::Constellation::GPS
                             ? kOmegaGps
                             : system == core::Constellation::BeiDou
                                   ? kOmegaBds
                                   : system == core::Constellation::Galileo ? kOmegaGalileo : 0.0;
  if (!(omega_e > 0.0)) {
    throw std::invalid_argument("Earth rotation is unsupported for this constellation");
  }
  // 发射系到接收系的旋转角为负的地球自转角，变换保持向量范数不变。
  const double angle = -omega_e * flight_time_s;
  const double sin_angle = std::sin(angle);
  const double cos_angle = std::cos(angle);
  const EcefVector result{cos_angle * position_ecef.x -
                              sin_angle * position_ecef.y,
                          sin_angle * position_ecef.x +
                              cos_angle * position_ecef.y,
                          position_ecef.z};
  if (!finite(result.x) || !finite(result.y) || !finite(result.z)) {
    throw std::runtime_error("ECEF rotation produced non-finite output");
  }
  return result;
}

}  // 命名空间 rtk::navigation
