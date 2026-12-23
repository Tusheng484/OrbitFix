#include "rtk/decode/events.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
namespace rtk::decode {
namespace {
void station_valid(const StationId& station) {
  if(station.source.empty() || (station.role!=StationRole::Base && station.role!=StationRole::Rover))
    throw std::invalid_argument("Invalid station identity");
}
}
void validate_station_info(const BaseStationInfo& i) {
  // 坐标和不确定度按分量检查有限性；平方范数只用于排除全零/近零坐标，不替代地理基准校验。
  station_valid(i.station);
  if(i.frame.empty() || i.coordinate_source.empty() || i.antenna.empty() || i.receiver.empty() ||
     !std::isfinite(i.coordinate_epoch_year) || i.coordinate_epoch_year<1980 || i.coordinate_epoch_year>2100 ||
     (i.reference!=CoordinateReference::Monument && i.reference!=CoordinateReference::AntennaReferencePoint))
    throw std::invalid_argument("Incomplete station metadata");
  double norm=0;
  for(std::size_t k=0;k<3;++k) {
    if(!std::isfinite(i.ecef_m[k]) || !std::isfinite(i.antenna_hen_m[k]) ||
       (i.sigma_ecef_m && (!std::isfinite((*i.sigma_ecef_m)[k]) || (*i.sigma_ecef_m)[k]<0)))
      throw std::invalid_argument("Invalid station coordinate/uncertainty");
    norm+=i.ecef_m[k]*i.ecef_m[k];
  }
  if(!std::isfinite(norm) || norm<1) throw std::invalid_argument("Missing station coordinates");
}
void JournalValidator::accept(const JournalEntry& e) {
  // 日志同时受三条序列约束：total_sequence/arrival_ns 全局递增，
  // 每个源的 stream_offset 连续递增，generation 变化只能通过更高代次体现。
  station_valid(e.station);
  if(e.kind<InputEventKind::Data || e.kind>InputEventKind::EndOfInput ||
     (e.kind==InputEventKind::Data?e.byte_length==0:e.byte_length!=0) ||
     e.byte_length>std::numeric_limits<std::uint64_t>::max()-e.stream_offset)
    throw std::invalid_argument("Invalid journal extent/event");
  if((total_ && e.total_sequence<=*total_) || (arrival_ && e.stamp.arrival_ns<*arrival_))
    throw std::invalid_argument("Nonmonotonic merged journal");
  const auto key=std::to_string(static_cast<int>(e.station.role))+":"+e.station.source;
  const auto it=sources_.find(key);
  if(it==sources_.end()) {
    if(sources_.size()>=2 || e.stream_offset!=0) throw std::invalid_argument("Invalid initial journal source");
  } else {
    const auto& old=it->second;
    if(e.stream_offset!=old.next_offset || e.stamp.generation<old.stamp.generation ||
       (e.stamp.generation==old.stamp.generation && e.stamp.sequence<=old.stamp.sequence))
      throw std::invalid_argument("Invalid journal source progression");
  }
  sources_[key]={e.stamp,e.stream_offset+e.byte_length};total_=e.total_sequence;arrival_=e.stamp.arrival_ns;
}
}
