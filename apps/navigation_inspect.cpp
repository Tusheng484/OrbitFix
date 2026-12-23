#include "rtk/decode/rinex_navigation.hpp"
#include "rtk/decode/novatel.hpp"
#include "rtk/navigation/satellite_state.hpp"
#include "rtk/navigation/store.hpp"
#include "rtk/core/time_system.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>

namespace {
nlohmann::json navigation_json(const rtk::navigation::BroadcastEphemeris& e) {
  // 输出广播参数和健康星的 60 秒后卫星状态，便于人工检查字段单位与轨道连续性。
  nlohmann::json row{{"system",std::string(1, rtk::core::constellation_code(e.satellite.constellation()))},
    {"prn",e.satellite.prn()},{"toe",e.toe.seconds()},{"toc",e.toc.seconds()},
    {"iode",e.orbit_issue},{"iodc",e.clock_issue},{"health",e.health==rtk::navigation::Health::Healthy?0:1},
    {"parameters",{e.sqrt_a_m_sqrt,e.eccentricity,e.inclination_rad,e.inclination_rate_rad_s,
      e.ascending_node_rad,e.ascending_node_rate_rad_s,e.argument_of_perigee_rad,e.mean_anomaly_rad,
      e.delta_mean_motion_rad_s,e.cuc_rad,e.cus_rad,e.crc_m,e.crs_m,e.cic_rad,e.cis_rad,
      e.af0_s,e.af1_s_s,e.af2_s_s2,e.tgd1_s.value_or(0),e.tgd2_s.value_or(0)}},
    {"available_at",e.available_at.seconds()}};
  if(e.health==rtk::navigation::Health::Healthy) {
    const auto s=rtk::navigation::compute_satellite_state(e,rtk::core::shift_seconds(e.toe,60));
    row["position"]={s.position_ecef.x,s.position_ecef.y,s.position_ecef.z};
    row["clock"]=s.clock_bias_s;
  }
  return row;
}
}
int inspect_navigation(const char* path,const char* catalog_path,bool oem) {
  // RINEX 与 OEM 共用 NavigationStore，输出格式一致；RINEX 拒绝记录计数并输出原因，
  // OEM 帧级诊断则按输入完整性错误直接终止检查。
  try {
    std::ifstream metadata(catalog_path);if(!metadata) throw std::runtime_error("Cannot open orbit catalog");
    const auto catalog=rtk::navigation::OrbitCatalog::read(metadata);
    std::ifstream input(path,std::ios::binary);if(!input) throw std::runtime_error("Cannot open navigation input");
    std::size_t count=0,unsupported=0;
    rtk::navigation::NavigationStore store(10000,100);
    auto emit=[&](const rtk::navigation::BroadcastEphemeris& e) {
      store.insert(e);std::cout<<navigation_json(e).dump()<<'\n';++count;
    };
    if(!oem) {
      rtk::decode::RinexNavigationReader reader(input,{rtk::decode::StationRole::Base,path},catalog);
      while(auto record=reader.next()) {
        if(record->ephemeris) emit(*record->ephemeris);else {
          ++unsupported;
          if(record->rejection_reason!="unsupported_constellation")
            std::cerr<<"rejected sequence="<<record->sequence<<" reason="<<record->rejection_reason<<'\n';
        }
      }
    } else {
      rtk::decode::NovatelDecoder reader({rtk::decode::StationRole::Base,path},catalog);
      std::vector<std::uint8_t> block(4096);std::uint64_t seq=0;
      while(input) {
        input.read(reinterpret_cast<char*>(block.data()),static_cast<std::streamsize>(block.size()));
        const auto size=input.gcount();if(!size) break;
        const auto batch=reader.feed({block.begin(),block.begin()+size},{0,seq++,0});
        if(!batch.diagnostics.empty()) throw std::runtime_error("OEM navigation decode diagnostic");
        for(const auto& e:batch.gps_ephemerides) emit(e.ephemeris);
        for(const auto& e:batch.bds_ephemerides) emit(e);
      }
      if(input.bad() || !reader.finish().diagnostics.empty()) throw std::runtime_error("Incomplete OEM input");
    }
    if(!std::cout) throw std::runtime_error("Navigation output failed");
    std::cerr<<"navigation_records="<<count<<" unsupported_records="<<unsupported<<'\n';
    return count?0:1;
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
