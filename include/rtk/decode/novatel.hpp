#pragma once
#include "rtk/decode/observation.hpp"
#include "rtk/core/signal_id.hpp"
#include "rtk/navigation/ephemeris.hpp"
#include "rtk/navigation/orbit_catalog.hpp"
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <variant>

namespace rtk::decode {
/// NovAtel RANGE 一条信号记录。raw_* 保留协议原值，带单位字段为米、周、Hz 或 dB-Hz。
struct SignalObservation {
  core::SatelliteId satellite;
  core::SignalId signal;
  double frequency_hz;
  double raw_pseudorange_m, raw_adr_cycles;
  float pseudorange_sigma_m, phase_sigma_cycles, raw_doppler_hz;
  float cn0_dbhz, lock_seconds;
  std::uint32_t tracking_status;
  bool parity_known, half_cycle_added;
  std::optional<double> pseudorange_m, phase_cycles, doppler_hz;
};
/// NovAtel RANGE 消息转换后的一个观测历元；unsupported_signals 记录未纳入统一信号表的条目。
struct ObservationEpoch {
  StationId station;
  core::GnssTime time;
  ChunkStamp completion;
  std::uint8_t time_status;
  std::uint32_t receiver_status;
  std::vector<SignalObservation> observations;
  std::size_t unsupported_signals = 0;
};
/// 将 OEM 原始历元映射到统一 MeasurementEpoch，并保留锁定、半周和噪声证据。
MeasurementEpoch normalize_observations(const ObservationEpoch& epoch);

/**
 * 依据 NovAtel OEM7 官方协议 (Table 8: GPS Reference Time Status):
 * 0: UNKNOWN (时钟尚未建立或未知，不可用于定位)
 * 20: APPROXIMATE (粗测)
 * 60: COARSETESTING
 * 80: COARSE
 * 100: COARSESTEERING
 * 120: FREEWHEELING (惯性滑行)
 * 130: FINECLOCK
 * 140: FINE
 * 150: FINESTEERING
 * 160: FINEBACKUPSTEERING
 * 170: EXTSTEER
 */
inline bool is_valid_oem_time_status(std::uint8_t status) noexcept {
  return status >= 80;
}

inline bool is_fine_oem_time_status(std::uint8_t status) noexcept {
  return status >= 130;
}

enum class Issue { InvalidHeader, InvalidLength, BadCrc, InvalidPayload,
                   UnsupportedMessage, Truncated, GenerationChanged, MissingOrbitMetadata };
inline std::string_view to_string(Issue issue) noexcept {
  switch (issue) {
    case Issue::InvalidHeader: return "invalid_header";
    case Issue::InvalidLength: return "invalid_length";
    case Issue::BadCrc: return "bad_crc";
    case Issue::InvalidPayload: return "invalid_payload";
    case Issue::UnsupportedMessage: return "unsupported_message";
    case Issue::Truncated: return "truncated";
    case Issue::GenerationChanged: return "generation_changed";
    case Issue::MissingOrbitMetadata: return "missing_orbit_metadata";
  }
  return "unknown";
}
/// OEM 帧级诊断及其在输入流中的字节偏移。
struct Diagnostic { Issue issue; std::uint64_t stream_offset; };
/// OEM GPS 广播星历及接收机状态元数据。
struct GpsEphemerisRecord {
  StationId station;
  ChunkStamp completion;
  std::uint8_t time_status;
  std::uint32_t receiver_status;
  navigation::BroadcastEphemeris ephemeris;
  core::GnssTime subframe_time;
  std::uint32_t raw_health;
  bool anti_spoofing;
  double corrected_mean_motion_rad_s;
};
/// 解码批次中各类结果的标签，ordered_events 用它恢复原始帧顺序。
enum class MessageKind {
  ObservationEpoch,
  GpsEphemeris,
  BdsEphemeris,
  Diagnostic
};
/// DecodeBatch 中某个数组元素在原始输入中的出现位置。
struct NovatelEventRef {
  MessageKind kind;
  std::size_t index;
};
/// NovAtel 解码一次 feed/finish 的结果。各数组拥有自己的对象，ordered_events 只保存索引。
struct DecodeBatch {
  std::vector<ObservationEpoch> epochs;
  std::vector<Diagnostic> diagnostics;
  std::vector<GpsEphemerisRecord> gps_ephemerides;
  std::vector<navigation::BroadcastEphemeris> bds_ephemerides;
  std::vector<NovatelEventRef> ordered_events;
};
// 每站独立实例；支持 OEM 长二进制头及第一天线的 RANGE、GPSEPHEM。
// 调用方逐批消费结果；finish 清空尾部残帧，连接切换通过 generation 显式标记。
class NovatelDecoder {
 public:
  /// 创建单站解码器；catalog 仅用于 BDS 广播消息的轨道分类。
  explicit NovatelDecoder(StationId station, navigation::OrbitCatalog catalog = {});
  /// 追加一块字节并尽可能产出完整帧；stamp 必须相对上次调用单调递增。
  DecodeBatch feed(const std::vector<std::uint8_t>& bytes, ChunkStamp stamp);
  /// 结束输入；未完成帧会产生 Truncated 诊断并被丢弃。
  DecodeBatch finish();
  std::size_t buffered_bytes() const noexcept { return buffer_.size(); }
  const StationId& station_id() const noexcept { return station_; }
  const navigation::OrbitCatalog& catalog() const noexcept { return catalog_; }
  std::uint64_t stream_offset() const noexcept { return offset_; }
 private:
  void drain(DecodeBatch& result, ChunkStamp stamp);
  StationId station_;
  navigation::OrbitCatalog catalog_;
  std::vector<std::uint8_t> buffer_;
  std::optional<ChunkStamp> previous_;
  std::uint64_t offset_ = 0;
};
}  // 命名空间 rtk::decode
