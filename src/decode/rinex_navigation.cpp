#include "rtk/decode/rinex_navigation.hpp"
#include "rtk/core/time_system.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace rtk::decode {
namespace {
// 导航记录按系统和记录类型使用固定宽度字段；该层只负责语法解析，物理范围交由
// navigation::validate_ephemeris 统一校验。
double number(std::string value) {
  std::replace(value.begin(),value.end(),'D','E');
  std::istringstream in(value);double x;std::string extra;
  if(!(in>>x) || in>>extra || !std::isfinite(x)) throw std::invalid_argument("Invalid RINEX navigation number");
  return x;
}
std::uint32_t unsigned_number(double x,std::uint32_t max) {
  if(x<0 || x>max || std::floor(x)!=x) throw std::invalid_argument("Invalid navigation integer");
  return static_cast<std::uint32_t>(x);
}
core::GnssTime native_time(bool bds,std::int64_t week,double sow) {
  if(sow<0 || sow>=604800) throw std::invalid_argument("Invalid navigation seconds of week");
  const auto whole=static_cast<std::int64_t>(sow);
  const auto ns=std::llround((sow-static_cast<double>(whole))*1e9);
  return bds?core::from_bdt_week(week,whole,ns):core::GnssTime::from_gps_week(week,whole,ns);
}
}
bool RinexNavigationReader::line(std::string& row) {
  row.clear();char c;
  while(input_.get(c)) {
    if(c=='\n') { if(!row.empty() && row.back()=='\r') row.pop_back();return true; }
    if(row.size()>=4096) throw std::invalid_argument("Navigation line exceeds limit");
    row.push_back(c);
  }
  if(input_.bad() || !input_.eof()) throw std::runtime_error("Navigation read failed");
  if(!row.empty() && row.back()=='\r') row.pop_back();
  return !row.empty();
}
RinexNavigationReader::RinexNavigationReader(std::istream& input,StationId station,navigation::OrbitCatalog catalog)
 :input_(input),station_(std::move(station)),catalog_(std::move(catalog)) {
  if(station_.source.empty() || (station_.role!=StationRole::Base && station_.role!=StationRole::Rover))
    throw std::invalid_argument("Invalid station");
  std::string row;
  if(!line(row) || row.size()<80 || row.substr(60,20)!="RINEX VERSION / TYPE" || row[20]!='N')
    throw std::invalid_argument("Expected RINEX navigation header");
  std::istringstream version(row.substr(0,9));version>>header_.version;
  header_.records.push_back(row);
  if(header_.version!="3.04" && header_.version!="3.05") throw std::invalid_argument("Unsupported navigation version");
  for(int n=0;n<10000;++n) {
    if(!line(row)) throw std::invalid_argument("Truncated navigation header");
    header_.records.push_back(row);
    if(row.size()>=73 && row.substr(60,13)=="END OF HEADER") return;
  }
  throw std::invalid_argument("Navigation header exceeds limit");
}
std::optional<RinexNavigationRecord> RinexNavigationReader::next() {
  if(failed_) throw std::logic_error("Navigation reader failed; create a new reader");
  try {
    // 一条 RINEX 3 广播星历由首行和若干续行组成；先读取完整记录，避免半条记录进入导航库。
    std::string row;if(!line(row)) return {};
    if(row.size()<23) throw std::invalid_argument("Truncated navigation epoch");
    const char sys=row[0];
    if(std::string("GCEJIRS").find(sys)==std::string::npos) throw std::invalid_argument("Unknown navigation constellation");
    const int lines=sys=='S'?3:sys=='R'?(header_.version=="3.05"?4:3):7;
    const bool supported=sys=='G' || sys=='C' || sys=='E';
    const auto prn=unsigned_number(number(row.substr(1,2)),sys=='G'?32:99);
    if(prn==0 || (sys=='C' && prn>63) || (sys=='E' && prn>36)) throw std::invalid_argument("Invalid navigation PRN");
    std::array<std::optional<double>,31> fields{};
    auto parse=[&](const std::string& text,std::size_t start,int count,int offset) {
      for(int i=0;i<count;++i) {
        const auto pos=start+19*static_cast<std::size_t>(i);
        const auto field=pos<text.size()?text.substr(pos,19):std::string{};
        if(field.find_first_not_of(' ')!=std::string::npos) fields[static_cast<std::size_t>(offset+i)]=number(field);
      }
    };
    core::CivilTime calendar{};
    if(supported) {
      std::istringstream date(row.substr(3,20));
      if(!(date>>calendar.year>>calendar.month>>calendar.day>>calendar.hour>>calendar.minute>>calendar.second))
        throw std::invalid_argument("Invalid navigation calendar");
      parse(row,23,3,0);
    }
    for(int i=0;i<lines;++i) {
      if(!line(row) || row.size()<4 || row.substr(0,4)!="    ") throw std::invalid_argument("Truncated navigation continuation");
      if(supported) parse(row,4,4,3+4*i);
    }
    const auto seq=sequence_++;
    if(!supported) return RinexNavigationRecord{{},sys,seq,"unsupported_constellation"};
    auto get=[&](int i) { if(!fields[static_cast<std::size_t>(i)]) throw std::invalid_argument("Missing required navigation field");return *fields[static_cast<std::size_t>(i)]; };
    const bool bds=sys=='C';using C=core::Constellation;using B=core::FrequencyBand;using T=core::TrackingCode;
    // 真实混合文件含不健康的全零占位和损坏历史轨道；显式隔离，不产生可传播星历。
    const bool galileo = sys == 'E';
    if (galileo) {
      // RINEX 3.05 A8: I/NAV source (E1B or E5b-I), E1/E5b clock reference.
      constexpr unsigned inav_sources = (1u << 0) | (1u << 2);
      constexpr unsigned clock_mask = (1u << 8) | (1u << 9);
      const auto sources = unsigned_number(get(20), 1023);
      if (!(sources & inav_sources) || (sources & clock_mask) != (1u << 9)) {
        return RinexNavigationRecord{{},sys,seq,"unsupported_galileo_navigation_message"};
      }
    }
    // I/NAV only reports E1B and E5b health. The E5a bits describe F/NAV.
    constexpr unsigned inav_health_mask = 0x1c7;
    const auto health = unsigned_number(get(24), galileo ? 511 : bds ? 1 : 63);
    if ((galileo ? health & inav_health_mask : health) != 0) {
      return RinexNavigationRecord{{},sys,seq,"unhealthy_navigation_record"};
    }
    const auto constellation = galileo ? C::Galileo : bds ? C::BeiDou : C::GPS;
    navigation::BroadcastEphemeris e(core::SatelliteId(constellation,static_cast<std::uint16_t>(prn)));
    // RINEX Galileo week is aligned to continuous GPS week (A8).
    e.toc=core::from_gpst_calendar(calendar);if(bds) e.toc=core::shift_seconds(e.toc,14);
    const auto week=unsigned_number(get(21),10000);
    e.toe=native_time(bds,week,get(11));
    if(std::abs(core::seconds_between(e.toe,e.toc))>302400) throw std::invalid_argument("Navigation week/calendar mismatch");
    // 发射周内秒可超出一周，RINEX 用它表示跨周消息；以 toc 为基准选择最近周。
    const auto tx=get(27);
    if (galileo && tx == 999999999.999) {
      return RinexNavigationRecord{{},sys,seq,"unknown_galileo_transmission_time"};
    }
    if(std::abs(tx)>1209600) throw std::invalid_argument("Invalid transmission time");
    e.available_at=core::shift_seconds(native_time(bds,week,0),static_cast<std::int64_t>(std::floor(tx)));
    e.available_at=core::GnssTime(e.available_at.seconds(),std::llround((tx-std::floor(tx))*1e9));
    if(core::seconds_between(e.available_at,e.toc)>302400) e.available_at=core::shift_seconds(e.available_at,-604800);
    if(core::seconds_between(e.available_at,e.toc)<-302400) e.available_at=core::shift_seconds(e.available_at,604800);
    e.orbit=bds?catalog_.lookup(e.satellite,e.toe):navigation::OrbitClass::Meo;
    using Message = navigation::NavigationMessage;
    if (galileo) e.message = Message::GalileoInav;
    else if (bds) e.message = e.orbit == navigation::OrbitClass::Geo ? Message::BdsD2 : Message::BdsD1;
    e.health = navigation::Health::Healthy;
    e.orbit_issue=unsigned_number(get(3),galileo?1023:bds?31:255);
    e.clock_issue=galileo?e.orbit_issue:unsigned_number(get(bds?28:26),bds?31:1023);
    if(!bds && !galileo && (e.clock_issue&255)!=e.orbit_issue) throw std::invalid_argument("GPS issue mismatch");
    e.af0_s=get(0);e.af1_s_s=get(1);e.af2_s_s2=get(2);
    e.crs_m=get(4);e.delta_mean_motion_rad_s=get(5);e.mean_anomaly_rad=get(6);
    e.cuc_rad=get(7);e.eccentricity=get(8);e.cus_rad=get(9);e.sqrt_a_m_sqrt=get(10);
    e.cic_rad=get(12);e.ascending_node_rad=get(13);e.cis_rad=get(14);e.inclination_rad=get(15);
    e.crc_m=get(16);e.argument_of_perigee_rad=get(17);e.ascending_node_rate_rad_s=get(18);e.inclination_rate_rad_s=get(19);
    if (const auto accuracy = get(23); !galileo || accuracy > 0.0) e.accuracy_m = accuracy;
    e.tgd1_s=get(25);if(bds || galileo) e.tgd2_s=get(26);
    if(!bds && !galileo && fields[28] && *fields[28]>0) e.fit_interval_s=*fields[28]*3600;
    e.source=station_.source;e.source_sequence=seq;
    e.record_id=e.source+":"+(station_.role==StationRole::Base?"base:":"rover:")+std::to_string(seq);
    if (galileo) e.supported_signals = {{C::Galileo,B::E1,T::C},{C::Galileo,B::E5b,T::Q}};
    else if (bds) e.supported_signals = {{C::BeiDou,B::B1,T::I},{C::BeiDou,B::B3,T::I}};
    else e.supported_signals = {{C::GPS,B::L1,T::CA},{C::GPS,B::L2,T::W}};
    navigation::validate_ephemeris(e);return RinexNavigationRecord{e,sys,seq};
  } catch(...) { failed_=true;throw; }
}
}
