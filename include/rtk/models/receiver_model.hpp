#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/core/gnss_time.hpp"
#include "rtk/decode/observation.hpp"
#include "rtk/navigation/ephemeris.hpp"
#include "rtk/navigation/satellite_state.hpp"

#include "rtk/models/signal_profile.hpp"

#include <Eigen/Core>
#include <optional>
#include <string>
#include <string_view>

namespace rtk::models {

inline constexpr double kSpeedOfLight = 299792458.0;
inline constexpr double kGpsF1Hz = 1575420000.0;
inline constexpr double kGpsF2Hz = 1227600000.0;
inline constexpr double kGpsAlphaIf =
    (kGpsF1Hz * kGpsF1Hz) / (kGpsF1Hz * kGpsF1Hz - kGpsF2Hz * kGpsF2Hz);
inline constexpr double kGpsBetaIf =
    -(kGpsF2Hz * kGpsF2Hz) / (kGpsF1Hz * kGpsF1Hz - kGpsF2Hz * kGpsF2Hz);

enum class TroposphereModel {
  StandardSaastamoinen,
  Off
};

// 电离层和对流层枚举是模型选择器，不代表输入数据已经完成对应改正。

inline std::string_view to_string(TroposphereModel model) noexcept {
  switch (model) {
    case TroposphereModel::StandardSaastamoinen:
      return "standard_saastamoinen";
    case TroposphereModel::Off:
      return "off";
  }
  return "unknown";
}

enum class IonosphereModel {
  GpsIf
};

inline std::string_view to_string(IonosphereModel model) noexcept {
  switch (model) {
    case IonosphereModel::GpsIf:
      return "gps_if";
  }
  return "unknown";
}

enum class QualityProfile {
  General,
  Task1Strict
};

inline std::string_view to_string(QualityProfile profile) noexcept {
  switch (profile) {
    case QualityProfile::General:
      return "general";
    case QualityProfile::Task1Strict:
      return "task1_strict";
  }
  return "unknown";
}

struct ModelConfig {
  QualityProfile quality_profile = QualityProfile::General;  // 质量门限策略
  double elevation_deg = 10.0;       // 最低高度角，deg；与函数入参 elevation_rad 不同
  double minimum_cn0_dbhz = 30.0;    // C/N0 下限，dB-Hz
  double code_a_m = 0.30;            // 码噪声常数项，m
  double code_b_m = 0.30;            // 码噪声仰角项，m
  double phase_a_m = 0.003;          // 相位噪声常数项，m
  double phase_b_m = 0.003;          // 相位噪声仰角项，m
  TroposphereModel troposphere = TroposphereModel::StandardSaastamoinen; // 对流层模型
  IonosphereModel ionosphere = IonosphereModel::GpsIf; // 无电离层组合模型
};

enum class SignalQualityRejection {
  None,
  LowElevation,
  MissingCn0,
  NonFiniteCn0,
  LowCn0
};

inline std::string_view to_string(SignalQualityRejection rejection) noexcept {
  switch (rejection) {
    case SignalQualityRejection::None:
      return "none";
    case SignalQualityRejection::LowElevation:
      return "low_elevation";
    case SignalQualityRejection::MissingCn0:
      return "missing_cn0";
    case SignalQualityRejection::NonFiniteCn0:
      return "non_finite_cn0";
    case SignalQualityRejection::LowCn0:
      return "low_cn0";
  }
  return "unknown";
}

struct SignalQualityAssessment {
  bool passed = true;  // 是否通过当前质量策略
  SignalQualityRejection rejection = SignalQualityRejection::None;  // 首个拒绝原因
  double elevation_deg = 0.0;  // 由几何计算得到的高度角，deg
  std::optional<double> cn0_dbhz;  // 输入 C/N0，dB-Hz；缺失与非有限分开处理
};

struct DualSignalQualityAssessment {
  bool passed = true;
  SignalQualityAssessment first;
  SignalQualityAssessment second;
  SignalQualityRejection primary_rejection = SignalQualityRejection::None;
};

/** 集中评估单信号的质量（高度角与载噪比）。
 * 依据 ModelConfig::quality_profile：
 * - Task1Strict：高度角必须 >= elevation_deg，载噪比必须严格 > minimum_cn0_dbhz，缺失或非有限一律拒绝。
 * - General：高度角低于 elevation_deg 拒绝，非有限载噪比拒绝，低于 minimum_cn0_dbhz 拒绝；缺失载噪比允许通过（标记后续降权）。
 */
SignalQualityAssessment assess_signal_quality(
    const decode::SignalMeasurement& meas,
    double elevation_rad,
    const ModelConfig& cfg);

/** 集中评估双频信号质量。
 * 当任一频点不达标时 passed = false，并记录首要排除原因。
 */
DualSignalQualityAssessment assess_dual_signal_quality(
    const decode::SignalMeasurement& m1,
    const decode::SignalMeasurement& m2,
    double elevation_rad,
    const ModelConfig& cfg);

struct Geometry {
  Eigen::Vector3d satellite_receive_ecef_m = Eigen::Vector3d::Zero(); // 接收历元 ECEF，m
  Eigen::Vector3d los_receiver_to_satellite = Eigen::Vector3d::Zero(); // 接收机指向卫星的单位向量
  double range_m = 0.0;            // 接收系几何距离，m
  double elevation_rad = 0.0;      // 高度角，rad
  double azimuth_rad = 0.0;        // 方位角，rad
  double satellite_clock_s = 0.0;  // 发射时刻卫星钟偏差，s
  core::GnssTime transmit_time = core::GnssTime(0, 0); // 信号发射时刻，连续 GPST
  std::string ephemeris_id;        // 用于审计的星历记录身份
  navigation::OrbitClass orbit = navigation::OrbitClass::Meo;
};

struct CodeRow {
  core::SatelliteId satellite;      // 行对应的卫星
  double observed_if_m = 0.0;       // 观测无电离层伪距，m
  double predicted_if_m = 0.0;      // 当前线性化点预测值，m
  double variance_m2 = 0.0;         // 该行观测方差，m²
  Eigen::RowVector4d jacobian = Eigen::RowVector4d::Zero(); // 对 [dX,dY,dZ,clock_bias_m] 的偏导
  Geometry geometry;                // 生成该行时使用的几何快照

  CodeRow(core::SatelliteId sat, double obs, double pred, double var,
          const Eigen::RowVector4d& jac, const Geometry& geom)
      : satellite(sat), observed_if_m(obs), predicted_if_m(pred),
        variance_m2(var), jacobian(jac), geometry(geom) {}
};

struct DualFreqCode {
  double code_if_m = 0.0;   // 无电离层组合伪距，m
  double variance_m2 = 0.0; // 组合方差，m²；默认假设两频观测独立
};

/** 计算指定双频信号配置下的无电离层伪距组合及组合方差。
 * P_IF = alpha * P1 + beta * P2
 * var_IF = alpha^2 * var1 + beta^2 * var2
 */
DualFreqCode compute_dual_if_code(double p1_m, double p2_m,
                                 double sigma1_m, double sigma2_m,
                                 const DualSignalProfile& profile);

/** 计算 GPS L1/L2 无电离层伪距组合及组合方差。
 * P_IF = alpha * P1 + beta * P2
 * var_IF = alpha^2 * var1 + beta^2 * var2
 */
DualFreqCode compute_gps_if_code(double p1_m, double p2_m,
                                 double sigma1_m, double sigma2_m);

/** 评估信号发射时刻固定点迭代、地球自转改正（Sagnac）与接收系几何关系。
 * 固定点迭代：t_tx = receive_tag - code_if_m / c - dt_sat(t_tx)，最多 10 次，收敛阈值 1 ns。
 * 卫星位置经信号光行时间自转变换至接收历元 ECEF。
 */
Geometry evaluate_geometry(const navigation::BroadcastEphemeris& eph,
                          core::GnssTime receive_tag,
                          double code_if_m,
                          const core::Ecef& receiver);

/** 标准大气 Saastamoinen 天顶与斜延迟模型。
 * 输入纬度为弧度、大地高为 m、高度角为弧度；适用范围为大地高 h in [-100, 10000] m，
 * 且 elevation_rad >= 10 度（约 0.1745 rad）。
 * 超出范围抛出 std::domain_error。
 */
double saastamoinen_troposphere(double lat_rad, double height_m, double elevation_rad);

/** 从单颗卫星的双频测量值与星历快照构建线性化 CodeRow。
 * 支持 GPS (L1C/L2W) 与 BDS (B1I/B3I) 等 DualSignalProfile。
 * 若高度角低于门限、信噪比不达标或缺少双频伪距，返回 std::nullopt。
 */
std::optional<CodeRow> build_dual_code_row(
    const navigation::BroadcastEphemeris& eph,
    core::GnssTime receive_tag,
    const decode::SignalMeasurement& m1,
    const decode::SignalMeasurement& m2,
    const core::Ecef& receiver,
    const ModelConfig& model_cfg,
    const DualSignalProfile& profile);

/** 单频粗定位码行。只接受 GPS L1 C/A 或 BDS B1I；广播钟的 TGD
 * 按该码频率加入预测值，未知电离层按零均值先验增加方差，不伪造第二频点。
 */
std::optional<CodeRow> build_single_code_row(
    const navigation::BroadcastEphemeris& eph,
    core::GnssTime receive_tag,
    const decode::SignalMeasurement& measurement,
    const core::Ecef& receiver,
    const ModelConfig& model_cfg,
    double iono_sigma_m);

/** 从单颗 GPS 卫星的 L1/L2 测量值与星历快照构建线性化 CodeRow。
 * 若高度角低于门限、信噪比不达标或缺少双频伪距，返回 std::nullopt。
 */
std::optional<CodeRow> build_code_row(
    const navigation::BroadcastEphemeris& eph,
    core::GnssTime receive_tag,
    const decode::SignalMeasurement& m1,
    const decode::SignalMeasurement& m2,
    const core::Ecef& receiver,
    const ModelConfig& model_cfg);

}  // namespace rtk::models
