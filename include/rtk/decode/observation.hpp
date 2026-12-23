#pragma once
#include "rtk/core/gnss_time.hpp"
#include "rtk/core/signal_id.hpp"
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace rtk::decode {
/// 观测所属测站角色；角色参与流合并和星历记录身份，不能用站名替代。
enum class StationRole { Base, Rover };
/// 观测源的稳定身份。source 通常是文件路径或连接标识，必须在同一数据流中保持不变。
struct StationId {
  StationRole role;
  std::string source;

  bool operator==(const StationId& other) const noexcept {
    return role == other.role && source == other.source;
  }
  bool operator!=(const StationId& other) const noexcept {
    return !(*this == other);
  }
  bool operator<(const StationId& other) const noexcept {
    if (role != other.role) return role < other.role;
    return source < other.source;
  }
};
/// 输入块完成时的顺序元数据。
/// generation 用于区分重连前后的字节流，sequence 在单代内严格递增，arrival_ns 为单调到达时间；
/// 离线文件可将 arrival_ns 置零，但这不表示真实采集时刻。
// 元数据取自完成记录的输入块；离线文件的 arrival_ns=0，不代表实时时钟。
struct ChunkStamp { std::uint64_t generation=0, sequence=0, arrival_ns=0; };
/// 解码器产生的观测格式。
enum class ObservationSource { NovatelRange, Rinex3 };
inline constexpr const char* signal_support_version="gps-1c-2w_bds-2i-6i_v1";
/// 接收机对一条信号的质量和锁定证据。数值单位与对应观测字段一致，缺失值表示协议未提供。
struct TrackingEvidence {
  std::optional<double> pseudorange_sigma_m{}, phase_sigma_cycles{}, doppler_sigma_hz{}, cn0_sigma_dbhz{};
  std::optional<double> lock_seconds{};
  std::optional<std::uint32_t> raw_status{};
  std::optional<bool> half_cycle_added{}, code_locked{}, phase_locked{};
};
/// 单颗卫星单个信号的归一化观测。
/// pseudorange_m、phase_cycles、doppler_hz 和 cn0_dbhz 分别为米、周、Hz 和 dB-Hz；
/// phase_cycles 是通过来源格式锁定/半周规则后可供解算使用的相位，无法确认时保持为空。
struct SignalMeasurement {
  core::SatelliteId satellite;
  core::SignalId signal;
  double frequency_hz;
  std::optional<double> pseudorange_m, phase_cycles, doppler_hz, cn0_dbhz;
  // 保留来源中的原始相位；半周不明确时仅 raw_phase_cycles 可有值，phase_cycles 留空。
  std::optional<double> raw_phase_cycles;
  std::optional<bool> loss_of_lock, half_cycle_ambiguous;
  std::optional<std::uint8_t> rinex_lli, rinex_ssi;
  TrackingEvidence tracking{};
};
/// 一个接收机时刻的观测快照及解码诊断。
/// signals 只包含支持的星座/信号；unsupported_* 记录被识别但没有进入统一信号表的数量。
struct MeasurementEpoch {
  StationId station;
  core::GnssTime time;
  ChunkStamp completion;
  ObservationSource source;
  std::vector<SignalMeasurement> signals;
  bool receiver_reset=false;
  std::optional<double> receiver_clock_offset_s;
  bool clock_offset_applied=false;
  std::size_t unsupported_satellites=0;
  std::optional<std::uint8_t> receiver_time_status{};
  std::optional<std::uint32_t> receiver_status{};
  std::size_t unsupported_signals=0;
  // Monotonic decode-event cutoff for forward navigation selection. File inputs
  // retain legacy behavior by making all source sequences visible by default.
  std::uint64_t navigation_cutoff_sequence = std::numeric_limits<std::uint64_t>::max();
};
}  // 命名空间 rtk::decode
