#pragma once

#include "rtk/core/satellite_id.hpp"
#include "rtk/core/signal_id.hpp"

#include <array>
#include <optional>
#include <string>

namespace rtk::models {

/// 真空光速，单位 m/s；此处独立定义以避免 signal_profile 与 receiver_model 互相包含。
inline constexpr double kSpeedOfLightMps = 299792458.0;

// ── GPS 频率与波长 ──────────────────────────────────────────────
/// GPS L1 C/A 频率 (Hz)。ICD-GPS-200，表 3-IV。
inline constexpr double kGpsL1Hz = 1575420000.0;
/// GPS L2 P(Y)/W 频率 (Hz)。ICD-GPS-200，表 3-IV。
inline constexpr double kGpsL2Hz = 1227600000.0;
/// GPS L1 波长 (m) = c / f_L1。
inline constexpr double kGpsL1WavelengthM = kSpeedOfLightMps / kGpsL1Hz;
/// GPS L2 波长 (m) = c / f_L2。
inline constexpr double kGpsL2WavelengthM = kSpeedOfLightMps / kGpsL2Hz;

// ── BDS 频率与波长 ──────────────────────────────────────────────
/// BDS B1I 频率 (Hz)。BDS-SIS-ICD-B1I-3.0，§5.2.4.2。
inline constexpr double kBdsB1IHz = 1561098000.0;
/// BDS B3I 频率 (Hz)。BDS-SIS-ICD-B3I-1.0，§5.2.4.2。
inline constexpr double kBdsB3IHz = 1268520000.0;
/// BDS B1I 波长 (m) = c / f_B1I。
inline constexpr double kBdsB1IWavelengthM = kSpeedOfLightMps / kBdsB1IHz;
/// BDS B3I 波长 (m) = c / f_B3I。
inline constexpr double kBdsB3IWavelengthM = kSpeedOfLightMps / kBdsB3IHz;

/// 解算器支持的系统，顺序也用于 SPP 系统与参考钟输出。
inline constexpr std::array kSupportedConstellations{
    core::Constellation::GPS, core::Constellation::BeiDou, core::Constellation::Galileo};

/// 双频信号配置文件：描述一个星座用于组合的两个信号、频率及波长派生关系。
struct DualSignalProfile {
  core::Constellation constellation;  ///< 信号所属星座
  core::SignalId first;    ///< 第一频率信号 ID（GPS: L1/CA；BDS: B1/I）
  core::SignalId second;   ///< 第二频率信号 ID（GPS: L2/W；BDS: B3/I）
  double first_hz;         ///< 第一频率，Hz；必须为有限正数
  double second_hz;        ///< 第二频率，Hz；必须为有限正数且与 first 不同
  const char* group_bias_class = "";
  const char* broadcast_bias_class = "";

  /// 第一频率波长 (m) = c / first_hz。
  [[nodiscard]] double first_wavelength_m() const noexcept {
    return kSpeedOfLightMps / first_hz;
  }
  /// 第二频率波长 (m) = c / second_hz。
  [[nodiscard]] double second_wavelength_m() const noexcept {
    return kSpeedOfLightMps / second_hz;
  }
};

/// 双差分组键：标识一组可以进行内部双差且共享接收机/卫星偏差结构的观测。
/// 不同星座、不同码型、不同偏差类的观测属于不同分组，
/// 跨组之间**禁止**构造双差。
struct DdGroupKey {
  core::Constellation constellation;
  core::SignalId first;       ///< 第一频率信号 ID
  core::SignalId second;      ///< 第二频率信号 ID
  std::string bias_class;     ///< 偏差兼容类标识

  bool operator<(const DdGroupKey& other) const noexcept {
    if (constellation != other.constellation) {
      return static_cast<std::uint8_t>(constellation) <
             static_cast<std::uint8_t>(other.constellation);
    }
    if (first != other.first) return first < other.first;
    if (second != other.second) return second < other.second;
    return bias_class < other.bias_class;
  }

  bool operator==(const DdGroupKey& other) const noexcept {
    return constellation == other.constellation &&
           first == other.first &&
           second == other.second &&
           bias_class == other.bias_class;
  }

  bool operator!=(const DdGroupKey& other) const noexcept {
    return !(*this == other);
  }
};

/// 查询指定星座支持的双频信号配置文件；返回值包含频率和信号 ID 的完整配对。
/// 返回 nullopt 表示该星座在本项目中未实现双频支持。
/// 支持 GPS L1C/L2W、BeiDou B1I/B3I 与 Galileo E1C/E5bQ。
[[nodiscard]] std::optional<DualSignalProfile> dual_profile(
    core::Constellation constellation);

/// 判定给定信号配置文件在指定接收机配对类和卫星偏差类下是否属于已知兼容分组。
///
/// 返回 nullopt 表示**无法确定兼容分组**——此时该组的模糊度**仅允许浮点估计**，
/// 不得参与整数固定。这不等于随机分配一个可固定组。
///
/// @param profile         双频信号配置文件
/// @param receiver_pair_class  接收机配对类标识（如 "leica_leica"、"unknown"）
/// @param satellite_bias_class 卫星偏差类标识（如 "gps_block_iif"、"unknown"）
/// @return 兼容分组键；nullopt 若无法确定
[[nodiscard]] std::optional<DdGroupKey> compatible_group(
    const DualSignalProfile& profile,
    const std::string& receiver_pair_class,
    const std::string& satellite_bias_class);

/// 依据基站与流动站硬件型号（如 NovAtel、Leica、Trimble 等）推导已登记的接收机配对类。
/// 该推导只使用显式型号规则，不从坐标或观测结果猜测；若任一端无法确认，返回 "unknown"。
[[nodiscard]] std::string deduce_receiver_pair_class(
    const std::string& base_receiver,
    const std::string& rover_receiver);

[[nodiscard]] inline std::string default_signal_bias_class(const core::SignalId& sig) {
  // 仅返回已登记信号的默认标签；未知信号返回空串，由兼容性检查拒绝固定。
  if (sig.constellation() == core::Constellation::GPS) {
    if (sig.band() == core::FrequencyBand::L1) return "gps_1c";
    if (sig.band() == core::FrequencyBand::L2) return "gps_2w";
  } else if (sig.constellation() == core::Constellation::BeiDou) {
    if (sig.band() == core::FrequencyBand::B1) return "bds_b1i";
    if (sig.band() == core::FrequencyBand::B3) return "bds_b3i";
  }
  if (sig == core::SignalId(core::Constellation::Galileo, core::FrequencyBand::E1,
                           core::TrackingCode::C)) return "galileo_1c";
  if (sig == core::SignalId(core::Constellation::Galileo, core::FrequencyBand::E5b,
                           core::TrackingCode::Q)) return "galileo_7q";
  return "";
}

}  // namespace rtk::models
