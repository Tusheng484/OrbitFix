#include "rtk/decode/novatel.hpp"
#include "rtk/core/time_system.hpp"
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace rtk::decode {
namespace {
class Reader {
 public:
  explicit Reader(const std::vector<std::uint8_t>& data) : data_(data) {}
  std::uint64_t integer(std::size_t pos, std::size_t size) const {
    // 先检查剩余长度，再按小端组合整数，避免未对齐访问及严格别名违规。
    if (pos > data_.size() || size > data_.size() - pos || size > 8)
      throw std::invalid_argument("truncated field");
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < size; ++i) value |= std::uint64_t(data_[pos+i]) << (8*i);
    return value;
  }
  double real64(std::size_t pos) const {
    // 整数位模式经 memcpy 转换为 IEEE 754 浮点数，不解引用类型转换指针。
    static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559);
    auto bits = integer(pos,8); double value; std::memcpy(&value,&bits,8); return value;
  }
  float real32(std::size_t pos) const {
    static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559);
    auto bits = static_cast<std::uint32_t>(integer(pos,4));
    float value; std::memcpy(&value,&bits,4); return value;
  }
 private: const std::vector<std::uint8_t>& data_;
};
std::uint32_t crc(const std::vector<std::uint8_t>& bytes, std::size_t n) {
  // OEM7 使用 CRC-32 反射多项式；校验范围包含同步头至 payload，排除末尾 CRC 字段。
  std::uint32_t value=0;
  for (std::size_t i=0;i<n;++i) {
    value ^= bytes[i];
    for (int b=0;b<8;++b) value=(value>>1)^((value&1)?0xedb88320U:0U);
  }
  return value;
}
ObservationEpoch range(const std::vector<std::uint8_t>& bytes,
                       const StationId& station, ChunkStamp stamp) {
  Reader r(bytes); const auto h=bytes[3];
  const auto length=r.integer(8,2);
  if (length<4 || (length-4)%44!=0 || r.integer(h,4)!=(length-4)/44)
    throw std::invalid_argument("RANGE record count/length mismatch");
  const auto ms=r.integer(16,4);
  if (ms>=604800000) throw std::invalid_argument("invalid GPS milliseconds");
  ObservationEpoch epoch{station,core::GnssTime::from_gps_week(
      static_cast<std::int64_t>(r.integer(14,2)),static_cast<std::int64_t>(ms/1000),
      static_cast<std::int64_t>(ms%1000)*1000000),stamp,bytes[13],
      static_cast<std::uint32_t>(r.integer(20,4)),{},0};
  // RANGE payload 是 4 字节记录数后接固定 44 字节信号项；先按状态筛选支持的星座/码型。
  for (std::size_t p=h+4;p<h+length;p+=44) {
    const auto status=static_cast<std::uint32_t>(r.integer(p+40,4));
    const auto system=(status>>16)&7, type=(status>>21)&31;
    using C=core::Constellation; using B=core::FrequencyBand; using T=core::TrackingCode;
    C c; B band; T code; double hz;
    if (system==0 && type==0) { c=C::GPS;band=B::L1;code=T::CA;hz=1575.42e6; }
    else if (system==0 && type==9) { c=C::GPS;band=B::L2;code=T::W;hz=1227.60e6; }
    else if (system==4 && (type==0 || type==4)) { c=C::BeiDou;band=B::B1;code=T::I;hz=1561.098e6; }
    else if (system==4 && (type==2 || type==6)) { c=C::BeiDou;band=B::B3;code=T::I;hz=1268.52e6; }
    else { ++epoch.unsupported_signals; continue; }
    const auto prn=r.integer(p,2);
    if (prn==0 || (c==C::GPS && prn>32) || (c==C::BeiDou && prn>63))
      throw std::invalid_argument("PRN outside supported constellation range");
    SignalObservation o{core::SatelliteId(c,static_cast<std::uint16_t>(prn)),
      core::SignalId(c,band,code),hz,r.real64(p+4),r.real64(p+16),
      r.real32(p+12),r.real32(p+24),r.real32(p+28),r.real32(p+32),r.real32(p+36),
      status,(status&0x800)!=0,(status&0x10000000)!=0,{},{},{}};
    for (double value : {o.raw_pseudorange_m,o.raw_adr_cycles,double(o.pseudorange_sigma_m),
         double(o.phase_sigma_cycles),double(o.raw_doppler_hz),double(o.cn0_dbhz),double(o.lock_seconds)})
      if (!std::isfinite(value)) throw std::invalid_argument("nonfinite observation");
    if (o.pseudorange_sigma_m<0 || o.phase_sigma_cycles<0 || o.lock_seconds<0)
      throw std::invalid_argument("negative uncertainty or lock time");
    if ((status&0x1000)!=0 && o.raw_pseudorange_m>0) {
      o.pseudorange_m=o.raw_pseudorange_m;
      // 统一相位符号只转换一次；半周已添加位单独保留，不重复补偿半周。
      // 未知奇偶性可能含半周模糊度，此时仅保留原始 ADR，不输出有效相位。
    }
    // 依据 NovAtel 协议：只要码锁定 (0x1000) 或相位锁定 (0x400) 其一有效，多普勒即物理有效。
    if (((status&0x1000)!=0 || (status&0x400)!=0) && std::isfinite(o.raw_doppler_hz)) {
      o.doppler_hz=o.raw_doppler_hz;
    }
    if((status&0x400)!=0) {
      if(o.parity_known) o.phase_cycles=-o.raw_adr_cycles;
    }
    for (const auto& existing:epoch.observations)
      if (existing.satellite==o.satellite && existing.signal==o.signal)
        throw std::invalid_argument("duplicate signal");
    epoch.observations.push_back(std::move(o));
  }
  return epoch;
}
core::GnssTime week_time(std::int64_t week, double sow) {
  if (!std::isfinite(sow) || sow<0 || sow>=604800)
    throw std::invalid_argument("invalid ephemeris seconds of week");
  const auto seconds=static_cast<std::int64_t>(sow);
  return core::GnssTime::from_gps_week(week,seconds,
      std::llround((sow-static_cast<double>(seconds))*1e9));
}
GpsEphemerisRecord gps_ephemeris(const std::vector<std::uint8_t>& bytes,
    const StationId& station, ChunkStamp stamp, std::uint64_t offset) {
  Reader r(bytes); const std::size_t h=bytes[3];
  if (r.integer(8,2)!=224) throw std::invalid_argument("GPSEPHEM length mismatch");
  // 同时校验 PRN、IODE/IODC 一致性和健康位，避免把相邻消息的字段误解释为星历。
  const auto prn=r.integer(h,4), iode=r.integer(h+16,4), iodc=r.integer(h+160,4);
  if (prn<1 || prn>32 || iode>255 || iode!=r.integer(h+20,4) ||
      iodc>1023 || (iodc&255)!=iode || r.integer(h+204,4)>1)
    throw std::invalid_argument("invalid GPSEPHEM identity or issue");
  const auto ms=r.integer(16,4);
  if (ms>=604800000) throw std::invalid_argument("invalid GPS milliseconds");
  using C=core::Constellation; using B=core::FrequencyBand; using T=core::TrackingCode;
  navigation::BroadcastEphemeris e{core::SatelliteId(C::GPS,static_cast<std::uint16_t>(prn))};
  const auto week=static_cast<std::int64_t>(r.integer(h+24,4));
  e.toe=week_time(week,r.real64(h+32));
  // toc 没有单独周号，选取距离完整 toe 最近的周；不改变显式 toe 周。
  auto toc_week=week;
  const auto toc_sow=r.real64(h+164), toe_sow=r.real64(h+32);
  if (toc_sow-toe_sow>302400) --toc_week;
  else if (toc_sow-toe_sow< -302400) ++toc_week;
  e.toc=week_time(toc_week,toc_sow);
  const auto subframe=week_time(static_cast<std::int64_t>(r.integer(h+28,4)),r.real64(h+4));
  e.available_at=core::GnssTime::from_gps_week(static_cast<std::int64_t>(r.integer(14,2)),
      static_cast<std::int64_t>(ms/1000),static_cast<std::int64_t>(ms%1000)*1000000);
  const auto health=static_cast<std::uint32_t>(r.integer(h+12,4));
  e.health=health==0?navigation::Health::Healthy:navigation::Health::Unhealthy;
  e.orbit_issue=static_cast<std::uint32_t>(iode);e.clock_issue=static_cast<std::uint32_t>(iodc);
  e.source_sequence=stamp.sequence;e.source=station.source;
  // 偏移可区分同一块中的多帧；代次和站角色隔离重连及双端来源。
  e.record_id=station.source+":"+(station.role==StationRole::Base?"base:":"rover:")+
      std::to_string(stamp.generation)+":"+std::to_string(offset);
  e.supported_signals={core::SignalId(C::GPS,B::L1,T::CA),core::SignalId(C::GPS,B::L2,T::W)};
  e.sqrt_a_m_sqrt=std::sqrt(r.real64(h+40));
  e.delta_mean_motion_rad_s=r.real64(h+48);e.mean_anomaly_rad=r.real64(h+56);
  e.eccentricity=r.real64(h+64);e.argument_of_perigee_rad=r.real64(h+72);
  e.cuc_rad=r.real64(h+80);e.cus_rad=r.real64(h+88);
  e.crc_m=r.real64(h+96);e.crs_m=r.real64(h+104);
  e.cic_rad=r.real64(h+112);e.cis_rad=r.real64(h+120);
  e.inclination_rad=r.real64(h+128);e.inclination_rate_rad_s=r.real64(h+136);
  e.ascending_node_rad=r.real64(h+144);e.ascending_node_rate_rad_s=r.real64(h+152);
  e.tgd1_s=r.real64(h+172);e.af0_s=r.real64(h+180);
  e.af1_s_s=r.real64(h+188);e.af2_s_s2=r.real64(h+196);
  const auto motion=r.real64(h+208), variance=r.real64(h+216);
  if (!std::isfinite(motion) || motion<=0 || !std::isfinite(variance) || variance<0)
    throw std::invalid_argument("invalid GPSEPHEM motion or variance");
  e.accuracy_m=std::sqrt(variance);
  // 消息不含拟合区间，沿用导航层的保守默认边界。
  navigation::validate_ephemeris(e);
  return {station,stamp,bytes[13],static_cast<std::uint32_t>(r.integer(20,4)),
      std::move(e),subframe,health,r.integer(h+204,4)!=0,motion};
}
navigation::BroadcastEphemeris bds_ephemeris(const std::vector<std::uint8_t>& bytes,
    const StationId& station, ChunkStamp stamp,std::uint64_t offset,const navigation::OrbitCatalog& catalog) {
  // BDS 时间使用 BDT 周和周内秒；available_at 仍来自接收机 GPS 时间戳。
  Reader r(bytes);const std::size_t h=bytes[3];
  if(r.integer(8,2)!=196) throw std::invalid_argument("BDSEPHEMERIS length mismatch");
  const auto prn=r.integer(h,4),week=r.integer(h+4,4),health=r.integer(h+16,4);
  const auto toc=r.integer(h+40,4),toe=r.integer(h+72,4),ms=r.integer(16,4);
  if(prn<1 || prn>63 || week>10000 || health>1 || toc>=604800 || toe>=604800 || ms>=604800000 ||
     r.integer(h+36,4)>31 || r.integer(h+68,4)>31) throw std::invalid_argument("Invalid BDS metadata");
  using C=core::Constellation;using B=core::FrequencyBand;using T=core::TrackingCode;
  navigation::BroadcastEphemeris e(core::SatelliteId(C::BeiDou,static_cast<std::uint16_t>(prn)));
  e.toe=core::from_bdt_week(static_cast<std::int64_t>(week),static_cast<std::int64_t>(toe));
  auto toc_week=static_cast<std::int64_t>(week);
  const auto delta=static_cast<std::int64_t>(toc)-static_cast<std::int64_t>(toe);
  if(delta>302400) --toc_week;else if(delta< -302400) ++toc_week;
  e.toc=core::from_bdt_week(toc_week,static_cast<std::int64_t>(toc));
  e.available_at=core::GnssTime::from_gps_week(static_cast<std::int64_t>(r.integer(14,2)),
    static_cast<std::int64_t>(ms/1000),static_cast<std::int64_t>(ms%1000)*1000000);
  e.health=health==0?navigation::Health::Healthy:navigation::Health::Unhealthy;
  e.accuracy_m=r.real64(h+8);e.tgd1_s=r.real64(h+20);e.tgd2_s=r.real64(h+28);
  e.clock_issue=static_cast<std::uint32_t>(r.integer(h+36,4));e.orbit_issue=static_cast<std::uint32_t>(r.integer(h+68,4));
  e.af0_s=r.real64(h+44);e.af1_s_s=r.real64(h+52);e.af2_s_s2=r.real64(h+60);
  e.sqrt_a_m_sqrt=r.real64(h+76);e.eccentricity=r.real64(h+84);e.argument_of_perigee_rad=r.real64(h+92);
  e.delta_mean_motion_rad_s=r.real64(h+100);e.mean_anomaly_rad=r.real64(h+108);e.ascending_node_rad=r.real64(h+116);
  e.ascending_node_rate_rad_s=r.real64(h+124);e.inclination_rad=r.real64(h+132);e.inclination_rate_rad_s=r.real64(h+140);
  e.cuc_rad=r.real64(h+148);e.cus_rad=r.real64(h+156);e.crc_m=r.real64(h+164);e.crs_m=r.real64(h+172);
  e.cic_rad=r.real64(h+180);e.cis_rad=r.real64(h+188);
  e.source=station.source;e.source_sequence=stamp.sequence;
  e.record_id=station.source+":"+(station.role==StationRole::Base?"base:":"rover:")+std::to_string(stamp.generation)+":"+std::to_string(offset);
  e.supported_signals={{C::BeiDou,B::B1,T::I},{C::BeiDou,B::B3,T::I}};
  // 坏数值优先报告为 payload 错误；仅完整有效的帧才能归因于元数据缺失。
  navigation::validate_ephemeris_parameters(e);
  e.orbit=catalog.lookup(e.satellite,e.toe);
  e.message=e.orbit==navigation::OrbitClass::Geo?navigation::NavigationMessage::BdsD2:navigation::NavigationMessage::BdsD1;
  navigation::validate_ephemeris(e);return e;
}
}  // 匿名命名空间
NovatelDecoder::NovatelDecoder(StationId station,navigation::OrbitCatalog catalog) : station_(std::move(station)),catalog_(std::move(catalog)) {
  if (station_.source.empty() || (station_.role!=StationRole::Base && station_.role!=StationRole::Rover))
    throw std::invalid_argument("invalid station");
  buffer_.reserve(65536);
}
DecodeBatch NovatelDecoder::feed(const std::vector<std::uint8_t>& bytes, ChunkStamp stamp) {
  DecodeBatch result;
  if (previous_) {
    if (stamp.generation<previous_->generation || stamp.arrival_ns<previous_->arrival_ns ||
        (stamp.generation==previous_->generation && stamp.sequence<=previous_->sequence))
      throw std::invalid_argument("nonmonotonic chunk metadata");
    if (stamp.generation!=previous_->generation) {
      Diagnostic diag{Issue::GenerationChanged,offset_};
      result.diagnostics.push_back(diag);
      result.ordered_events.push_back({MessageKind::Diagnostic, result.diagnostics.size() - 1});
      offset_+=buffer_.size(); buffer_.clear();
    }
  }
  previous_=stamp;
  for (auto byte:bytes) { buffer_.push_back(byte); drain(result,stamp); }
  return result;
}
void NovatelDecoder::drain(DecodeBatch& result, ChunkStamp stamp) {
  auto remove=[&](std::size_t n) { buffer_.erase(buffer_.begin(),buffer_.begin()+static_cast<std::ptrdiff_t>(n));offset_+=n; };
  auto bad=[&](Issue issue) {
    Diagnostic diag{issue,offset_};
    result.diagnostics.push_back(diag);
    result.ordered_events.push_back({MessageKind::Diagnostic, result.diagnostics.size() - 1});
    remove(1);
  };
  // 每次只从队首确认一帧：同步头、长度、完整 payload 和 CRC 均通过后才整体消费。
  // CRC 失败仅丢弃一个字节以保留重叠同步头；CRC 通过但 payload 无效时消费整帧。
  while (!buffer_.empty()) {
    if (buffer_[0]!=0xaa || (buffer_.size()>1 && buffer_[1]!=0x44) ||
        (buffer_.size()>2 && buffer_[2]!=0x12)) { remove(1);continue; }
    if (buffer_.size()<4) return;
    const std::size_t h=buffer_[3];
    if (h<28 || h>128) { bad(Issue::InvalidHeader);continue; }
    if (buffer_.size()<h) return;
    Reader r(buffer_); const auto length=static_cast<std::size_t>(r.integer(8,2));
    if (length>16384) { bad(Issue::InvalidLength);continue; }
    const auto total=h+length+4;
    // 当前块不足一整帧，等待下一次 feed。
    if (buffer_.size()<total) return;
    // CRC 失败只移除一个字节，继续搜索重叠同步头；有效帧则整体消费。
    if (crc(buffer_,total-4)!=r.integer(total-4,4)) { bad(Issue::BadCrc);continue; }
    const auto id=r.integer(4,2);
    if (buffer_[6]!=0 || (id!=43 && id!=7 && id!=1696)) {
      Diagnostic diag{Issue::UnsupportedMessage,offset_};
      result.diagnostics.push_back(diag);
      result.ordered_events.push_back({MessageKind::Diagnostic, result.diagnostics.size() - 1});
    } else {
      try {
        if (id==43) {
          result.epochs.push_back(range(buffer_,station_,stamp));
          result.ordered_events.push_back({MessageKind::ObservationEpoch, result.epochs.size() - 1});
        } else if(id==7) {
          result.gps_ephemerides.push_back(gps_ephemeris(buffer_,station_,stamp,offset_));
          result.ordered_events.push_back({MessageKind::GpsEphemeris, result.gps_ephemerides.size() - 1});
        } else {
          result.bds_ephemerides.push_back(bds_ephemeris(buffer_,station_,stamp,offset_,catalog_));
          result.ordered_events.push_back({MessageKind::BdsEphemeris, result.bds_ephemerides.size() - 1});
        }
      }
      catch (const navigation::MissingOrbitMetadata&) {
        Diagnostic diag{Issue::MissingOrbitMetadata,offset_};
        result.diagnostics.push_back(diag);
        result.ordered_events.push_back({MessageKind::Diagnostic, result.diagnostics.size() - 1});
      }
      catch (const std::invalid_argument&) {
        Diagnostic diag{Issue::InvalidPayload,offset_};
        result.diagnostics.push_back(diag);
        result.ordered_events.push_back({MessageKind::Diagnostic, result.diagnostics.size() - 1});
      }
    }
    remove(total);
  }
}
MeasurementEpoch normalize_observations(const ObservationEpoch& input) {
  // OEM ADR 在此按统一相位约定转换后保存为 raw_phase_cycles；phase_cycles 直接使用
  // RANGE 阶段已经判定的可用值，避免在归一化阶段再次翻转相位符号。
  MeasurementEpoch output{input.station,input.time,input.completion,ObservationSource::NovatelRange,{},false,{},false,0};
  output.receiver_time_status=input.time_status;output.receiver_status=input.receiver_status;
  output.unsupported_signals=input.unsupported_signals;
  for(const auto& raw:input.observations) {
    SignalMeasurement m{raw.satellite,raw.signal,raw.frequency_hz,raw.pseudorange_m,
      raw.phase_cycles,raw.doppler_hz,static_cast<double>(raw.cn0_dbhz),-raw.raw_adr_cycles,
      {},!raw.parity_known,{},{}};
    m.tracking.pseudorange_sigma_m=raw.pseudorange_sigma_m;
    m.tracking.phase_sigma_cycles=raw.phase_sigma_cycles;
    m.tracking.lock_seconds=raw.lock_seconds;m.tracking.raw_status=raw.tracking_status;
    m.tracking.half_cycle_added=raw.half_cycle_added;
    m.tracking.code_locked=(raw.tracking_status&0x1000)!=0;
    m.tracking.phase_locked=(raw.tracking_status&0x400)!=0;
    output.signals.push_back(std::move(m));
  }
  return output;
}
DecodeBatch NovatelDecoder::finish() {
  DecodeBatch result;
  if (!buffer_.empty()) {
    Diagnostic diag{Issue::Truncated,offset_};
    result.diagnostics.push_back(diag);
    result.ordered_events.push_back({MessageKind::Diagnostic, result.diagnostics.size() - 1});
  }
  offset_+=buffer_.size();buffer_.clear();return result;
}
}  // 命名空间 rtk::decode
