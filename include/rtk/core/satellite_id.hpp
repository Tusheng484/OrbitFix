#pragma once

#include <cstdint>
#include <functional>

namespace rtk::core {

enum class Constellation : std::uint8_t {
  Unknown = 0,
  GPS,
  GLONASS,
  Galileo,
  BeiDou,
  QZSS,
  IRNSS,
  SBAS,

  // 为偏好标题式名称的调用方提供可读别名；别名不创建新的枚举值。
  Gps = GPS,
  Glonass = GLONASS,
  BDS = BeiDou,
};

/// RINEX 系统码，用于配置与跨协议诊断。
[[nodiscard]] constexpr char constellation_code(Constellation system) noexcept {
  switch (system) {
    case Constellation::GPS: return 'G';
    case Constellation::BeiDou: return 'C';
    case Constellation::Galileo: return 'E';
    case Constellation::GLONASS: return 'R';
    case Constellation::QZSS: return 'J';
    case Constellation::IRNSS: return 'I';
    case Constellation::SBAS: return 'S';
    default: return '?';
  }
}

/// 卫星身份标识；PRN 明确限定在所属星座内，不能跨星座单独作为全局键。
class SatelliteId final {
 public:
  SatelliteId(Constellation constellation, std::uint16_t prn);

  /// 返回卫星所属星座。
  [[nodiscard]] Constellation constellation() const noexcept {
    return constellation_;
  }
  /// 返回该星座命名空间内的 PRN/卫星号。
  [[nodiscard]] std::uint16_t prn() const noexcept { return prn_; }

  friend constexpr bool operator==(const SatelliteId& lhs,
                                   const SatelliteId& rhs) noexcept {
    return lhs.constellation_ == rhs.constellation_ && lhs.prn_ == rhs.prn_;
  }
  friend constexpr bool operator!=(const SatelliteId& lhs,
                                   const SatelliteId& rhs) noexcept {
    return !(lhs == rhs);
  }
  friend constexpr bool operator<(const SatelliteId& lhs,
                                  const SatelliteId& rhs) noexcept {
    return static_cast<std::uint8_t>(lhs.constellation_) <
               static_cast<std::uint8_t>(rhs.constellation_) ||
           (lhs.constellation_ == rhs.constellation_ && lhs.prn_ < rhs.prn_);
  }

 private:
  Constellation constellation_;
  std::uint16_t prn_;
};

}  // 命名空间 rtk::core

template <>
struct std::hash<rtk::core::SatelliteId> {
  std::size_t operator()(const rtk::core::SatelliteId& id) const noexcept {
    return (static_cast<std::size_t>(
                static_cast<std::uint8_t>(id.constellation()))
            << 16) ^ id.prn();
  }
};
