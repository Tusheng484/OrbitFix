#pragma once
#include "rtk/decode/observation.hpp"
#include "rtk/navigation/orbit_catalog.hpp"
#include <istream>

namespace rtk::decode {
/// RINEX 导航头，records 原样保留电离层、时间系统和闰秒记录。
struct RinexNavigationHeader {
  std::string version;
  // 按值保留电离层、时间系统改正、闰秒及来源头；M2 按模型选择解析，不能默默丢弃。
  std::vector<std::string> records;
};
/// 一条导航记录的解析结果；不支持的星座或不健康记录返回空 ephemeris 和拒绝原因。
/// 字段格式或星历校验失败则由 reader 抛异常，不转换为此类拒绝记录。
struct RinexNavigationRecord {
  std::optional<navigation::BroadcastEphemeris> ephemeris;
  char system;
  std::uint64_t sequence;
  std::string rejection_reason{};
};
// 导航文件只有广播发射时间，没有本机到达时间；实时接入必须另外附到达事件。
class RinexNavigationReader {
 public:
  /// 读取 RINEX 导航文件并使用 catalog 判定 BDS 轨道消息类型。
  RinexNavigationReader(std::istream& input, StationId station, navigation::OrbitCatalog catalog);
  /// 返回下一条记录；EOF 返回空，格式错误抛出异常且后续调用不再继续解析。
  std::optional<RinexNavigationRecord> next();
  const RinexNavigationHeader& header() const noexcept { return header_; }
 private:
  bool line(std::string& row);
  std::istream& input_;
  StationId station_;
  navigation::OrbitCatalog catalog_;
  RinexNavigationHeader header_;
  std::uint64_t sequence_=0;
  bool failed_=false;
};
}
