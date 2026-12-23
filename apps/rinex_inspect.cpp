#include "rtk/decode/rinex_observation.hpp"
#include "rtk/decode/novatel.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>

namespace {
template<class T> nlohmann::json maybe(const std::optional<T>& value) {
  return value?nlohmann::json(*value):nlohmann::json(nullptr);
}
std::string suffix(const rtk::core::SignalId& signal) {
  using B=rtk::core::FrequencyBand;
  switch(signal.band()) { case B::L1:return "1C";case B::L2:return "2W";
    case B::B1:return "2I";case B::B3:return "6I";
    case B::E1:return "1C";case B::E5b:return "7Q";default:throw std::logic_error("Unsupported output signal"); }
}
}
int dump_oem_observations(const char* path) {
  // 以 4096 字节块驱动 OEM 解码器，输出已归一化观测；块边界不影响帧重组。
  try {
    std::ifstream input(path,std::ios::binary);if(!input) throw std::runtime_error("Cannot open OEM file");
    rtk::decode::NovatelDecoder reader({rtk::decode::StationRole::Rover,path});
    std::uint64_t seq=0;std::size_t epochs=0;std::vector<std::uint8_t> buffer(4096);
    while(input.read(reinterpret_cast<char*>(buffer.data()),4096) || input.gcount()>0) {
      const auto batch=reader.feed({buffer.begin(),buffer.begin()+input.gcount()},{0,seq++,0});
      if(!batch.diagnostics.empty()) throw std::runtime_error("OEM decode diagnostic");
      for(const auto& raw:batch.epochs) {
        const auto epoch=rtk::decode::normalize_observations(raw);
        nlohmann::json rows=nlohmann::json::array();
        for(const auto& m:epoch.signals) rows.push_back({
          {"system",std::string(1, rtk::core::constellation_code(m.satellite.constellation()))},
          {"prn",m.satellite.prn()},{"signal",suffix(m.signal)},
          {"P",maybe(m.pseudorange_m)},{"L",maybe(m.phase_cycles)},{"raw_L",maybe(m.raw_phase_cycles)},
          {"D",maybe(m.doppler_hz)},{"S",maybe(m.cn0_dbhz)},
          {"lli",nullptr},{"half_cycle_ambiguous",maybe(m.half_cycle_ambiguous)},
          {"lock_seconds",maybe(m.tracking.lock_seconds)}});
        std::cout<<nlohmann::json{{"kind","epoch"},{"gps_seconds",epoch.time.seconds()},
          {"nanoseconds",epoch.time.nanoseconds()},{"signals",rows}}.dump()<<'\n';++epochs;
      }
    }
    if(input.bad() || !reader.finish().diagnostics.empty() || !std::cout) throw std::runtime_error("Incomplete OEM I/O");
    return epochs?0:1;
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
int inspect_rinex(const char* path,bool dump) {
  // 统计模式只消费 reader 的公开记录，不根据样本数量推断定位精度或真值。
  try {
    std::ifstream input(path,std::ios::binary);
    if(!input) throw std::runtime_error("Cannot open RINEX file");
    rtk::decode::RinexObservationReader reader(input,{rtk::decode::StationRole::Rover,path});
    std::size_t epochs=0,events=0,signals=0,unsupported=0;
    std::map<std::string,std::size_t> valid_phases;
    std::optional<rtk::core::GnssTime> first,last;
    while(auto record=reader.next()) {
      if(const auto* event=std::get_if<rtk::decode::RinexEvent>(&*record)) {
        ++events;
        if(dump) std::cout<<nlohmann::json{{"kind","event"},{"flag",event->flag},{"sequence",event->completion.sequence}}.dump()<<'\n';
        continue;
      }
      const auto& epoch=std::get<rtk::decode::MeasurementEpoch>(*record);
      ++epochs;signals+=epoch.signals.size();unsupported+=epoch.unsupported_satellites;
      if(!first) first=epoch.time;
      last=epoch.time;
      nlohmann::json rows=nlohmann::json::array();
      for(const auto& m:epoch.signals) {
        const auto system=std::string(1, rtk::core::constellation_code(m.satellite.constellation()));
        const auto code=suffix(m.signal);
        if(m.phase_cycles) ++valid_phases[std::string(system)+code];
        if(dump) rows.push_back({{"system",system},{"prn",m.satellite.prn()},{"signal",code},
          {"frequency_hz",m.frequency_hz},{"P",maybe(m.pseudorange_m)},
          {"L",maybe(m.phase_cycles)},{"raw_L",maybe(m.raw_phase_cycles)},
          {"D",maybe(m.doppler_hz)},{"S",maybe(m.cn0_dbhz)},
          {"lli",maybe(m.rinex_lli)},{"ssi",maybe(m.rinex_ssi)}});
      }
      if(dump) std::cout<<nlohmann::json{{"kind","epoch"},{"gps_seconds",epoch.time.seconds()},
        {"nanoseconds",epoch.time.nanoseconds()},{"receiver_reset",epoch.receiver_reset},
        {"signals",rows}}.dump()<<'\n';
    }
    if(!dump) {
      const auto& h=reader.header();
      nlohmann::json declared=nlohmann::json::object();
      for(const auto& item:h.observation_types) declared[std::string(1,item.first)]=item.second;
      std::cout<<nlohmann::json{{"status",epochs&&signals?"ok":"empty"},{"version",h.version},
        {"marker",h.marker_name},{"epochs",epochs},{"events",events},{"signals",signals},
        {"unsupported_satellite_records",unsupported},{"declared_observation_types",declared},
        {"supported_signals",{"G1C","G2W","C2I","C6I","E1C","E7Q"}},
        {"valid_phases",valid_phases},{"first_gps_seconds",first?nlohmann::json(first->seconds()):nlohmann::json(nullptr)},
        {"last_gps_seconds",last?nlohmann::json(last->seconds()):nlohmann::json(nullptr)},
        {"positioning_available",false}}.dump(2)<<'\n';
    }
    if(!std::cout) throw std::runtime_error("RINEX output write failed");
    return epochs&&signals?0:1;
  } catch(const std::exception& error) {
    std::cerr<<"RINEX read failed: "<<error.what()<<'\n';return 1;
  }
}
