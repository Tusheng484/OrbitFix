#include "rtk/decode/rinex_observation.hpp"
#include "rtk/core/time_system.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace rtk::decode {
namespace {
// RINEX 定长字段读取：越过行尾时返回空串，由调用层决定该字段是否必需。
std::string field(const std::string& s, std::size_t p, std::size_t n) {
  return p<s.size()?s.substr(p,n):std::string{};
}
std::string trim(std::string s) {
  const auto start=s.find_first_not_of(' ');
  if(start==std::string::npos) return {};
  return s.substr(start,s.find_last_not_of(' ')-start+1);
}
int integer(const std::string& s) {
  const auto text=trim(s); int value=0;
  const auto result=std::from_chars(text.data(),text.data()+text.size(),value);
  if(text.empty() || result.ec!=std::errc{} || result.ptr!=text.data()+text.size())
    throw std::invalid_argument("Invalid RINEX integer");
  return value;
}
double real(std::string s) {
  s=trim(s);std::replace(s.begin(),s.end(),'D','E');
  if(s.empty()) throw std::invalid_argument("Empty RINEX number");
  std::size_t used=0; const auto value=std::stod(s,&used);
  if(used!=s.size() || !std::isfinite(value)) throw std::invalid_argument("Invalid RINEX number");
  return value;
}
core::GnssTime epoch_time(const std::string& s) {
  auto seconds=trim(field(s,19,11));const auto dot=seconds.find('.');
  const int whole=integer(seconds.substr(0,dot));std::int32_t ns=0;
  if(dot!=std::string::npos) {
    auto fraction=seconds.substr(dot+1);
    if(fraction.size()>9 || fraction.find_first_not_of("0123456789")!=std::string::npos)
      throw std::invalid_argument("Invalid RINEX fractional seconds");
    fraction.append(9-fraction.size(),'0');ns=integer(fraction);
  }
  return core::from_gpst_calendar({integer(field(s,2,4)),integer(field(s,7,2)),
    integer(field(s,10,2)),integer(field(s,13,2)),integer(field(s,16,2)),whole,ns});
}
std::optional<double> observable(const std::string& record,std::size_t index) {
  // 每个观测项占 16 列：14 列数值、1 列 LLI、1 列 SSI；零值按 RINEX 缺测处理。
  const auto text=trim(field(record,3+16*index,14));
  if(text.empty()) return {};
  const auto value=real(text);return value==0?std::nullopt:std::optional<double>(value);
}
std::optional<std::uint8_t> indicator(const std::string& record,std::size_t pos,int max) {
  const auto text=trim(field(record,pos,1));if(text.empty()) return {};
  const auto value=integer(text);
  if(value<0 || value>max) throw std::invalid_argument("Invalid RINEX indicator");
  return static_cast<std::uint8_t>(value);
}
std::optional<std::size_t> index_of(const std::vector<std::string>& types,const std::string& code) {
  const auto it=std::find(types.begin(),types.end(),code);
  if(it==types.end()) return {};
  return static_cast<std::size_t>(it-types.begin());
}
std::optional<double> get(const std::string& row,const std::vector<std::string>& types,const std::string& code) {
  const auto index=index_of(types,code);return index?observable(row,*index):std::nullopt;
}
}
bool RinexObservationReader::line(std::string& value) {
  value.clear();char c;
  while(input_.get(c)) {
    if(c=='\n') { if(!value.empty() && value.back()=='\r') value.pop_back();return true; }
    if(value.size()>=16384) throw std::invalid_argument("RINEX line exceeds limit");
    value.push_back(c);
  }
  if(input_.bad() || !input_.eof()) throw std::runtime_error("RINEX read failure");
  if(!value.empty() && value.back()=='\r') value.pop_back();
  return !value.empty();
}
RinexObservationReader::RinexObservationReader(std::istream& input,StationId station)
  :input_(input),station_(std::move(station)) {
  if(station_.source.empty() || (station_.role!=StationRole::Base && station_.role!=StationRole::Rover))
    throw std::invalid_argument("Invalid station identity");
  std::string row;std::map<char,int> expected;char current=0;bool ended=false;
  std::optional<std::string> time_system;
  char file_system = ' ';
  // 头部先完整收集，再校验每个系统声明的观测数量，避免续行缺失时静默错位。
  while(line(row)) {
    if(header_.records.size()>=10000) throw std::invalid_argument("RINEX header exceeds limit");
    const auto label=trim(field(row,60,20));header_.records.push_back(row);
    if(header_.records.size()==1) {
      header_.version=trim(field(row,0,9));
      if(label!="RINEX VERSION / TYPE" || (header_.version!="3.04" && header_.version!="3.05") || field(row,20,1)!="O")
        throw std::invalid_argument("Expected RINEX 3.04/3.05 observations");
      if (row.size() > 40) file_system = row[40];
    }
    if(label=="MARKER NAME") header_.marker_name=trim(field(row,0,60));
    else if(label=="MARKER NUMBER") header_.marker_number=trim(field(row,0,60));
    else if(label=="REC # / TYPE / VERS") header_.receiver=field(row,0,60);
    else if(label=="ANT # / TYPE") header_.antenna=field(row,0,60);
    else if(label=="APPROX POSITION XYZ" || label=="ANTENNA: DELTA H/E/N") {
      std::array<double,3> xyz{real(field(row,0,14)),real(field(row,14,14)),real(field(row,28,14))};
      if(label=="APPROX POSITION XYZ") header_.approximate_xyz_m=xyz;else header_.antenna_hen_m=xyz;
    } else if(label=="INTERVAL") {
      header_.interval_s=real(field(row,0,10));
      if(*header_.interval_s<=0) throw std::invalid_argument("Invalid RINEX interval");
    } else if (label == "TIME OF FIRST OBS") time_system = trim(field(row,48,3));
    else if(label=="RCV CLOCK OFFS APPL") {
      const int applied=integer(field(row,0,6));
      if(applied!=0 && applied!=1) throw std::invalid_argument("Invalid RINEX clock flag");
      header_.clock_offset_applied=applied==1;
    } else if(label=="SYS / SCALE FACTOR" || label=="SYS / DCBS APPLIED" || label=="SYS / PCVS APPLIED") {
      throw std::invalid_argument("RINEX applied corrections/scaling not supported by this subset");
    } else if(label=="SYS / # / OBS TYPES") {
      if(!row.empty() && row[0]!=' ') {
        current=row[0];
        if(expected.count(current)) throw std::invalid_argument("Duplicate RINEX system header");
        expected[current]=integer(field(row,3,3));
        if(expected[current]<1 || expected[current]>64) throw std::invalid_argument("RINEX observation count exceeds subset");
      } else if(!current) throw std::invalid_argument("Orphan RINEX continuation");
      auto& types=header_.observation_types[current];
      for(std::size_t pos=7;pos<=55;pos+=4) {
        const auto code=trim(field(row,pos,3));if(code.empty()) continue;
        if(code.size()!=3 || std::find(types.begin(),types.end(),code)!=types.end())
          throw std::invalid_argument("Invalid or duplicate RINEX observation code");
        types.push_back(code);
      }
    } else if(label=="END OF HEADER") { ended=true;break; }
  }
  // GST calendar epochs align to GPST at whole seconds (RINEX 3.05 §4.1.3).
  // This short-baseline reader uses nominal alignment without applying broadcast GGTO.
  if (time_system && time_system->empty() && file_system == 'E' &&
      expected.size() == 1 && expected.count('E')) {
    time_system = "GAL";
  }
  if (!ended || expected.empty() || !time_system ||
      (*time_system != "GPS" && *time_system != "GAL")) {
    throw std::invalid_argument("Missing RINEX header or unsupported observation time system (GPS/GAL)");
  }
  for(const auto& item:expected)
    if(header_.observation_types[item.first].size()!=static_cast<std::size_t>(item.second))
      throw std::invalid_argument("RINEX observation header count mismatch");
}
std::optional<RinexRecord> RinexObservationReader::next() {
  if(failed_) throw std::logic_error("RINEX reader failed; create a new reader");
  try {
    std::string row;if(!line(row)) return {};
    if(row.empty() || row[0]!='>') throw std::invalid_argument("Expected RINEX epoch");
    const int flag=integer(field(row,31,1)), count=integer(field(row,32,3));
    if(flag<0 || flag>6 || count<0 || count>256) throw std::invalid_argument("Unsupported RINEX epoch flag/count");
    if(flag==3 || flag==4) throw std::invalid_argument("RINEX station/header updates are not supported");
    const ChunkStamp stamp{0,sequence_++,0};
    // flag 2/5/6 是事件记录：保留原始附加行，不能把它们伪装成普通观测历元。
    if(flag>=2) {
      RinexEvent event{flag,{},stamp,{}};
      if(!trim(field(row,2,28)).empty()) event.time=epoch_time(row);
      for(int i=0;i<count;++i) {
        if(!line(row)) throw std::invalid_argument("Truncated RINEX event");
        event.records.push_back(row);
      }
      return event;
    }
    const auto time=epoch_time(row);
    if(previous_ && time<=*previous_) throw std::invalid_argument("Nonmonotonic RINEX epoch");
    MeasurementEpoch epoch{station_,time,stamp,ObservationSource::Rinex3,{},flag==1,{},header_.clock_offset_applied,0};
    const auto clock=trim(field(row,41,15));
    if(!clock.empty()) {
      epoch.receiver_clock_offset_s=real(clock);
      if(!header_.clock_offset_applied && *epoch.receiver_clock_offset_s!=0)
        throw std::invalid_argument("Unapplied RINEX clock offset requires synchronization policy");
    }
    std::set<std::string> seen;
    // 对每颗卫星按头部声明顺序读取其全部观测续行；短行由 field() 映射为空值。
    for(int i=0;i<count;++i) {
      if(!line(row)) throw std::invalid_argument("Truncated RINEX observations");
      const auto sat=field(row,0,3);
      if(sat.size()!=3 || !seen.insert(sat).second) throw std::invalid_argument("Invalid or duplicate RINEX satellite");
      const int prn=integer(sat.substr(1));const char system=sat[0];
      if(prn<1 || !header_.observation_types.count(system)) throw std::invalid_argument("Undeclared RINEX satellite");
      const auto& types=header_.observation_types.at(system);
      if(row.size()>3+16*types.size() && !trim(row.substr(3+16*types.size())).empty())
        throw std::invalid_argument("Extra RINEX observation data");
      if(system!='G' && system!='C' && system!='E') { ++epoch.unsupported_satellites;continue; }
      if((system=='G' && prn>32) || (system=='C' && prn>63) || (system=='E' && prn>36)) throw std::invalid_argument("Unsupported RINEX PRN");
      using C=core::Constellation;using B=core::FrequencyBand;using T=core::TrackingCode;
      struct RinexSignal {
        const char* suffix;
        B band;
        T tracking;
        double frequency_hz;
      };
      using SignalPair = std::array<RinexSignal, 2>;
      static constexpr SignalPair gps{{{"1C", B::L1, T::CA, 1575420000.0},
                                        {"2W", B::L2, T::W, 1227600000.0}}};
      static constexpr SignalPair bds{{{"2I", B::B1, T::I, 1561098000.0},
                                        {"6I", B::B3, T::I, 1268520000.0}}};
      static constexpr SignalPair galileo{{{"1C", B::E1, T::C, 1575420000.0},
                                            {"7Q", B::E5b, T::Q, 1207140000.0}}};
      const auto constellation = system == 'G' ? C::GPS : system == 'C' ? C::BeiDou : C::Galileo;
      const auto& signals = system == 'G' ? gps : system == 'C' ? bds : galileo;
      for (const auto& signal : signals) {
        const std::string suffix = signal.suffix;
        SignalMeasurement m{core::SatelliteId(constellation,static_cast<std::uint16_t>(prn)),
          core::SignalId(constellation,signal.band,signal.tracking),
          signal.frequency_hz,
          {},{},{},{},{},{},{},{},{}};
        m.pseudorange_m=get(row,types,"C"+suffix);m.phase_cycles=get(row,types,"L"+suffix);
        m.raw_phase_cycles=m.phase_cycles;m.doppler_hz=get(row,types,"D"+suffix);m.cn0_dbhz=get(row,types,"S"+suffix);
        if(m.pseudorange_m && *m.pseudorange_m<0) throw std::invalid_argument("Negative RINEX pseudorange");
        const auto phase=index_of(types,"L"+suffix);
        if(phase) {
          m.rinex_lli=indicator(row,3+16*(*phase)+14,7);m.rinex_ssi=indicator(row,3+16*(*phase)+15,9);
          if(m.rinex_lli) {
            m.loss_of_lock=(*m.rinex_lli&1)!=0;m.half_cycle_ambiguous=(*m.rinex_lli&2)!=0;
            if(*m.half_cycle_ambiguous) m.phase_cycles.reset();
          }
        }
        if(m.pseudorange_m || m.raw_phase_cycles || m.doppler_hz || m.cn0_dbhz) epoch.signals.push_back(std::move(m));
      }
    }
    previous_=time;return epoch;
  } catch(...) { failed_=true;throw; }
}
}  // 命名空间 rtk::decode
