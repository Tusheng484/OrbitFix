#include "rtk/models/signal_profile.hpp"

namespace rtk::models {

std::optional<DualSignalProfile> dual_profile(
    core::Constellation constellation) {
  switch (constellation) {
    case core::Constellation::GPS: {
      // GPS L1 C/A (1575.42 MHz) + L2 W (1227.60 MHz)
      // ICD-GPS-200, Table 3-IV
      // RINEX 3 观测码: 1C → FrequencyBand::L1 / TrackingCode::CA
      //                 2W → FrequencyBand::L2 / TrackingCode::W
      return DualSignalProfile{
          core::Constellation::GPS,
          core::SignalId(core::Constellation::GPS, core::FrequencyBand::L1,
                         core::TrackingCode::CA),
          core::SignalId(core::Constellation::GPS, core::FrequencyBand::L2,
                         core::TrackingCode::W),
          kGpsL1Hz,
          kGpsL2Hz, "gps_1c2w", "gps_all_broadcast"};
    }
    case core::Constellation::BeiDou: {
      // BDS B1I (1561.098 MHz) + B3I (1268.52 MHz)
      // BDS-SIS-ICD-B1I-3.0, §5.2.4.2 / BDS-SIS-ICD-B3I-1.0, §5.2.4.2
      // RINEX 3 观测码: 2I → FrequencyBand::B1 / TrackingCode::I
      //                 6I → FrequencyBand::B3 / TrackingCode::I
      return DualSignalProfile{
          core::Constellation::BeiDou,
          core::SignalId(core::Constellation::BeiDou, core::FrequencyBand::B1,
                         core::TrackingCode::I),
          core::SignalId(core::Constellation::BeiDou, core::FrequencyBand::B3,
                         core::TrackingCode::I),
          kBdsB1IHz,
          kBdsB3IHz, "bds_b1ib3i", "bds_all_broadcast"};
    }
    case core::Constellation::Galileo:
      return DualSignalProfile{
          constellation,
          {constellation, core::FrequencyBand::E1, core::TrackingCode::C},
          {constellation, core::FrequencyBand::E5b, core::TrackingCode::Q},
          1575420000.0, 1207140000.0, "galileo_1c7q", "galileo_inav"};
    default:
      return std::nullopt;
  }
}

std::optional<DdGroupKey> compatible_group(
    const DualSignalProfile& profile,
    const std::string& receiver_pair_class,
    const std::string& satellite_bias_class) {
  // ── 拒绝空标识 ──────────────────────────────────────────────
  if (receiver_pair_class.empty() || satellite_bias_class.empty()) {
    return std::nullopt;
  }

  // ── 拒绝未知 / 未确认的配对 ─────────────────────────────────
  // 只有明确登记为兼容的接收机配对类和卫星偏差类才允许整数固定。
  // "unknown" 或其它未登记标识一律返回 nullopt，仅允许浮点。
  if (receiver_pair_class == "unknown" || satellite_bias_class == "unknown") {
    return std::nullopt;
  }

  // ── 根据星座和已登记的兼容条件返回分组键 ─────────────────────
  switch (profile.constellation) {
    case core::Constellation::GPS: {
      // GPS L1C/L2W：当前已知的兼容组。
      // 验证信号频率与已知 GPS 双频一致。
      if (profile.first_hz != kGpsL1Hz || profile.second_hz != kGpsL2Hz) {
        return std::nullopt;
      }
      // 已登记的 GPS 兼容接收机配对类：
      //   - "igs_reference": IGS 参考站已标定配对（如 Wettzell WTZR/WTZZ）
      //   - "leica_leica": 同厂商 Leica 接收机配对
      //   - "trimble_trimble": 同厂商 Trimble 接收机配对
      // 已登记的 GPS 兼容卫星偏差类：
      //   - "gps_block_iif", "gps_block_iiia", "gps_all_broadcast":
      //     GPS 广播钟差参考 L1 P(Y)，TGD 提供 L1-L2 群延迟
      if (receiver_pair_class == "igs_reference" ||
          receiver_pair_class == "leica_leica" ||
          receiver_pair_class == "trimble_trimble" ||
          receiver_pair_class == "novatel_novatel") {
        if (satellite_bias_class == "gps_block_iif" ||
            satellite_bias_class == "gps_block_iiia" ||
            satellite_bias_class == "gps_all_broadcast") {
          return DdGroupKey{
              core::Constellation::GPS,
              profile.first,
              profile.second,
              "gps_1c2w"};
        }
      }
      // 其它未登记的 GPS 接收机/卫星配对 → 不兼容
      return std::nullopt;
    }

    case core::Constellation::BeiDou: {
      // BDS B1I/B3I：当前已知的兼容组。
      // 验证信号频率与已知 BDS 双频一致。
      if (profile.first_hz != kBdsB1IHz || profile.second_hz != kBdsB3IHz) {
        return std::nullopt;
      }
      // 已登记的 BDS 兼容接收机配对类：
      //   - "igs_reference": IGS 参考站已标定配对
      //   - "novatel_novatel": 同厂商 NovAtel OEM719/729 配对
      // 已登记的 BDS 兼容卫星偏差类：
      //   - "bds_meo_igso": BDS-2/BDS-3 MEO/IGSO 卫星（统一广播钟差参考）
      //   - "bds_all_broadcast": BDS 广播钟差，B3I 参考
      // 注意：BDS GEO 的偏差兼容性尚未确认，不纳入此组。
      if (receiver_pair_class == "igs_reference" ||
          receiver_pair_class == "novatel_novatel" ||
          receiver_pair_class == "leica_leica" ||
          receiver_pair_class == "trimble_trimble") {
        if (satellite_bias_class == "bds_meo_igso" ||
            satellite_bias_class == "bds_all_broadcast") {
          return DdGroupKey{
              core::Constellation::BeiDou,
              profile.first,
              profile.second,
              "bds_b1ib3i"};
        }
      }
      return std::nullopt;
    }

    case core::Constellation::Galileo: {
      const auto expected = *dual_profile(profile.constellation);
      if (receiver_pair_class == "leica_leica" &&
          satellite_bias_class == expected.broadcast_bias_class &&
          profile.first == expected.first && profile.second == expected.second &&
          profile.first_hz == expected.first_hz && profile.second_hz == expected.second_hz) {
        return DdGroupKey{profile.constellation, profile.first, profile.second,
                          expected.group_bias_class};
      }
      return std::nullopt;
    }
    default:
      return std::nullopt;
  }
}

namespace {
std::string to_upper_str(std::string_view s) {
  std::string result;
  result.reserve(s.size());
  for (char c : s) {
    result.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
  }
  return result;
}
}  // namespace

std::string deduce_receiver_pair_class(
    const std::string& base_receiver,
    const std::string& rover_receiver) {
  // R01: 必须双端均明确已知硬件型号，单端已知或双端均未知一律判定为 unknown
  if (base_receiver.empty() || rover_receiver.empty()) {
    return "unknown";
  }
  const std::string b = to_upper_str(base_receiver);
  const std::string r = to_upper_str(rover_receiver);

  const auto is_novatel = [](const std::string& s) {
    return s.find("NOVATEL") != std::string::npos || s.find("OEM7") != std::string::npos;
  };
  const auto is_leica = [](const std::string& s) {
    return s.find("LEICA") != std::string::npos;
  };
  const auto is_trimble = [](const std::string& s) {
    return s.find("TRIMBLE") != std::string::npos;
  };
  const auto is_javad = [](const std::string& s) {
    return s.find("JAVAD") != std::string::npos;
  };
  const auto is_igs = [](const std::string& s) {
    return s.find("IGS") != std::string::npos;
  };

  if (is_novatel(b) && is_novatel(r)) {
    return "novatel_novatel";
  }
  if (is_leica(b) && is_leica(r)) {
    return "leica_leica";
  }
  if (is_trimble(b) && is_trimble(r)) {
    return "trimble_trimble";
  }
  // IGS 参考站已标定配对 (双端明确登记为 IGS 标定组合，禁止从坐标框架 ITRF 猜测)
  if ((is_leica(b) && is_javad(r)) || (is_javad(b) && is_leica(r)) ||
      (is_trimble(b) && is_javad(r)) || (is_javad(b) && is_trimble(r)) ||
      (is_igs(b) && is_igs(r))) {
    return "igs_reference";
  }

  return "unknown";
}

}  // namespace rtk::models
