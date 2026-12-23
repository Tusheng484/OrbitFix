#pragma once
#include "rtk/navigation/ephemeris.hpp"
#include <istream>
#include <stdexcept>

namespace rtk::navigation {
class MissingOrbitMetadata : public std::invalid_argument {
 public:
  using std::invalid_argument::invalid_argument;
};
struct OrbitAssignment {
  core::SatelliteId satellite; // 被标注的卫星
  core::GnssTime begin, end; // 左闭右开；显式限定认证时间范围
  OrbitClass orbit; // MEO/IGSO/GEO 元数据
  std::string source; // 分配来源或数据版本
};
class OrbitCatalog {
 public:
  [[nodiscard]] bool empty() const noexcept { return entries_.empty(); }
  /// 添加一条轨道类别分配记录；时间范围必须非空且 begin < end。
  void add(OrbitAssignment entry);
  /// 查询指定时刻的轨道类别；无覆盖记录时抛出异常。
  OrbitClass lookup(core::SatelliteId satellite, core::GnssTime time) const;
  // 文本列：星座/PRN、起始 GPST 秒、终止 GPST 秒、MEO/IGSO/GEO、来源；# 为注释。
  static OrbitCatalog read(std::istream& input);
 private:
  std::vector<OrbitAssignment> entries_;
};
}
