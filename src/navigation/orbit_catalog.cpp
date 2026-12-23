#include "rtk/navigation/orbit_catalog.hpp"
#include <sstream>
#include <stdexcept>

namespace rtk::navigation {
void OrbitCatalog::add(OrbitAssignment e) {
  // 轨道类别是外部认证元数据；这里只接受北斗记录并拒绝时间重叠，
  // 避免同一卫星同一时刻存在两个无法确定优先级的类别。
  if(e.satellite.constellation()!=core::Constellation::BeiDou || e.end<=e.begin || e.source.empty() ||
     (e.orbit!=OrbitClass::Meo && e.orbit!=OrbitClass::Igso && e.orbit!=OrbitClass::Geo))
    throw std::invalid_argument("Invalid orbit assignment");
  for(const auto& old:entries_)
    if(old.satellite==e.satellite && e.begin<old.end && old.begin<e.end)
      throw std::invalid_argument("Overlapping orbit assignments");
  entries_.push_back(std::move(e));
}
OrbitClass OrbitCatalog::lookup(core::SatelliteId satellite,core::GnssTime time) const {
  // 区间采用 [begin,end)，与头文件和认证时间窗一致。
  for(const auto& e:entries_)
    if(e.satellite==satellite && e.begin<=time && time<e.end) return e.orbit;
  throw MissingOrbitMetadata("Missing orbit metadata for C"+std::to_string(satellite.prn())+" at GPST "+std::to_string(time.seconds()));
}
OrbitCatalog OrbitCatalog::read(std::istream& input) {
  // 文本读取设置行数和行长上限，逐行解析后复用 add 的区间/类别校验。
  OrbitCatalog result;std::string line;std::size_t count=0;
  while(std::getline(input,line)) {
    if(++count>10000 || line.size()>4096) throw std::invalid_argument("Orbit catalog exceeds limit");
    if(line.empty() || line[0]=='#') continue;
    std::istringstream row(line);int prn;std::int64_t begin,end;std::string orbit,source,extra;
    if(!(row>>prn>>begin>>end>>orbit>>source) || row>>extra || prn<1 || prn>63)
      throw std::invalid_argument("Invalid orbit catalog row");
    if(orbit!="MEO" && orbit!="IGSO" && orbit!="GEO") throw std::invalid_argument("Invalid orbit class");
    result.add({core::SatelliteId(core::Constellation::BeiDou,static_cast<std::uint16_t>(prn)),
      core::GnssTime(begin,0),core::GnssTime(end,0),
      orbit=="MEO"?OrbitClass::Meo:orbit=="IGSO"?OrbitClass::Igso:OrbitClass::Geo,source});
  }
  if(input.bad() || !input.eof()) throw std::runtime_error("Orbit catalog read failed");
  return result;
}
}
