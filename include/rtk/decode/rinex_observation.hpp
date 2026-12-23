#pragma once
#include "rtk/decode/observation.hpp"
#include <array>
#include <istream>
#include <map>
#include <variant>

namespace rtk::decode {
/// RINEX 观测文件头的规范化表示；records 保留原始头行，便于审计和复现。
struct RinexObservationHeader {
  std::string version, marker_name, marker_number, receiver, antenna;
  std::optional<std::array<double,3>> approximate_xyz_m, antenna_hen_m;
  std::optional<double> interval_s;
  bool clock_offset_applied=false;
  std::map<char,std::vector<std::string>> observation_types;
  // 保存相位改正等全部原始头记录，不重复应用已写入观测值的相位偏移。
  std::vector<std::string> records;
};
/// RINEX 历元事件（flag 2/5/6 等），不强行转换成观测历元。
struct RinexEvent {
  int flag;
  std::optional<core::GnssTime> time;
  ChunkStamp completion;
  std::vector<std::string> records;
};
using RinexRecord=std::variant<MeasurementEpoch,RinexEvent>;
// RINEX 3.04/3.05，GPST 或按整秒与 GPST 对齐的 GST；逐记录读取，有界行长及历元长度。
// 不支持的改正/动态换站/头更新明确失败，避免默默使用过期元数据。
class RinexObservationReader {
 public:
  /// 从 input 读取并校验 RINEX 3.04/3.05 GPS/GAL 时标观测头；reader 不接管 input 生命周期。
  RinexObservationReader(std::istream& input, StationId station);
  const RinexObservationHeader& header() const noexcept { return header_; }
  /// 读取下一条历元或事件；到达 EOF 返回空，可恢复的语义不明确输入会抛异常并使 reader 失效。
  std::optional<RinexRecord> next();
 private:
  bool line(std::string& value);
  std::istream& input_;
  StationId station_;
  RinexObservationHeader header_;
  std::optional<core::GnssTime> previous_;
  std::uint64_t sequence_=0;
  bool failed_=false;
};
}  // 命名空间 rtk::decode
