#pragma once
#include "rtk/decode/observation.hpp"
#include "rtk/navigation/ephemeris.hpp"
#include <array>
#include <map>
#include <variant>

namespace rtk::decode {
/// 基站坐标所引用的物理点：测量标志点或天线参考点（ARP）。
enum class CoordinateReference { Monument, AntennaReferencePoint };
/// 基站的坐标、天线偏心和接收机元数据。
/// ecef_m 单位为米；antenna_hen_m 按 Height/Up、East、North 顺序记录，单位为米。
/// reference 为 Monument 时，ecef_m 结合偏心换算为 ARP；为 ARP 时直接使用 ecef_m。
struct BaseStationInfo {
  StationId station;
  std::array<double,3> ecef_m;
  std::string frame;
  double coordinate_epoch_year;
  std::string coordinate_source;
  std::optional<std::array<double,3>> sigma_ecef_m;
  std::string receiver, antenna;
  CoordinateReference reference;
  std::array<double,3> antenna_hen_m; // 相对标志点的 ARP 偏心；米、椭球 Up。
};
/// 检查测站身份、坐标有限性、误差非负性和元数据完整性；失败抛出 std::invalid_argument。
void validate_station_info(const BaseStationInfo& info);
/// 观测弧的稳定键。number 在同一站、卫星、信号发生失锁或周跳后递增。
struct ArcId {
  StationId station;
  core::SatelliteId satellite;
  core::SignalId signal;
  std::uint64_t number;

  bool operator==(const ArcId& other) const noexcept {
    return station == other.station && satellite == other.satellite &&
           signal == other.signal && number == other.number;
  }
  bool operator!=(const ArcId& other) const noexcept {
    return !(*this == other);
  }
  bool operator<(const ArcId& other) const noexcept {
    if (station != other.station) return station < other.station;
    if (satellite != other.satellite) return satellite < other.satellite;
    if (signal != other.signal) return signal < other.signal;
    return number < other.number;
  }
};
/// 输入流事件类型；Data 表示字节范围，其余类型只携带事件语义。
enum class InputEventKind { Data, Connected, Disconnected, Timeout, Overflow, EndOfInput };
/// 输入源的诊断编码和人类可读详情。
struct InputDiagnostic { std::string code, detail; };
/// 连接生命周期事件及原因。
struct SourceEvent { InputEventKind kind;std::string reason; };
using DecodePayload=std::variant<MeasurementEpoch,navigation::BroadcastEphemeris,BaseStationInfo,InputDiagnostic,SourceEvent>;
// 不引用解码缓冲区；payload 按值拥有数据。total_sequence 由合流处唯一分配。
/// 合流后的拥有型解码事件；payload 按值保存，因此事件脱离输入缓冲区后仍可安全排队。
struct DecodeEvent { StationId station;ChunkStamp stamp;std::uint64_t total_sequence;DecodePayload payload; };
/// 可持久化事件日志的单条索引。stream_offset/byte_length 以字节计，非 Data 事件长度必须为零。
struct JournalEntry {
  static constexpr std::uint32_t schema_version=1;
  StationId station;
  ChunkStamp stamp;
  std::uint64_t total_sequence;
  InputEventKind kind;
  std::uint64_t stream_offset, byte_length; // 每源归档偏移跨重连连续；事件长度为零。
};
/// 归档文件的相对路径、摘要和字节数。
struct ArchiveArtifact {
  std::string relative_path, sha256;
  std::uint64_t byte_length;
};
// M0/M1 定义归档元数据；写盘和回放属于 M6。配置内容必须去除凭据后另存并摘要。
struct ArchiveManifest {
  static constexpr std::uint32_t schema_version=1;
  std::string software_revision, dependency_lock_sha256, signal_table_version;
  ArchiveArtifact sanitized_configuration, journal;
  struct StationArchive { BaseStationInfo info;ArchiveArtifact raw_stream; };
  std::vector<StationArchive> stations;
};
// 只验证契约，不实现 M6 网络/录制/回放。失败不改变状态。
class JournalValidator {
 public:
  /// 按合流顺序接收日志；检查全局序号、到达时间及每源字节区间的连续接续。
  void accept(const JournalEntry& entry);
 private:
  struct Cursor { ChunkStamp stamp;std::uint64_t next_offset; };
  std::map<std::string,Cursor> sources_;
  std::optional<std::uint64_t> total_{},arrival_{};
};
}
