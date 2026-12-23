#pragma once

#include "rtk/core/satellite_id.hpp"

#include <cstdint>
#include <functional>

namespace rtk::core {

enum class FrequencyBand : std::uint8_t {
  Unknown = 0,
  L1,
  L2,
  L5,
  // B1/B3 仅表示频段标识。B1I/B3I 由频段与 TrackingCode::I 共同表示；
  // 此枚举描述协议字段，不承担某一版本 ICD 的可用信号白名单。
  E1,
  E5a,
  E5b,
  E6,
  B1,
  B2,
  B3,
  G1,
  G2,
};

enum class TrackingCode : std::uint8_t {
  Unknown = 0,
  CA,
  P,
  W,
  I,
  Q,
  X,
  D,
  A,
  B,
  C,
  S,
};

// SignalCode 是协议适配器使用的透明别名；它与 TrackingCode 具有完全相同的
// 枚举值和比较语义，不引入新的信号类型。
using SignalCode = TrackingCode;

/// 信号身份标识。星座、频段和跟踪码是彼此独立的强类型字段；
/// PRN 或频率索引不能替代其中任何一个字段。
class SignalId final {
 public:
  SignalId(Constellation constellation, FrequencyBand band,
           TrackingCode tracking_code);

  /// 返回信号所属星座。星座不是由频段或跟踪码推导的。
  [[nodiscard]] Constellation constellation() const noexcept {
    return constellation_;
  }
  /// 返回协议层频段字段，例如 GPS L1 或 BeiDou B1。
  [[nodiscard]] FrequencyBand band() const noexcept { return band_; }
  /// 返回跟踪码字段，例如 CA、W 或 I。
  [[nodiscard]] TrackingCode tracking_code() const noexcept {
    return tracking_code_;
  }

  friend constexpr bool operator==(const SignalId& lhs,
                                   const SignalId& rhs) noexcept {
    return lhs.constellation_ == rhs.constellation_ && lhs.band_ == rhs.band_ &&
           lhs.tracking_code_ == rhs.tracking_code_;
  }
  friend constexpr bool operator!=(const SignalId& lhs,
                                   const SignalId& rhs) noexcept {
    return !(lhs == rhs);
  }
  friend constexpr bool operator<(const SignalId& lhs,
                                  const SignalId& rhs) noexcept {
    if (lhs.constellation_ != rhs.constellation_) {
      return static_cast<std::uint8_t>(lhs.constellation_) <
             static_cast<std::uint8_t>(rhs.constellation_);
    }
    if (lhs.band_ != rhs.band_) {
      return static_cast<std::uint8_t>(lhs.band_) <
             static_cast<std::uint8_t>(rhs.band_);
    }
    return static_cast<std::uint8_t>(lhs.tracking_code_) <
           static_cast<std::uint8_t>(rhs.tracking_code_);
  }

 private:
  Constellation constellation_;
  FrequencyBand band_;
  TrackingCode tracking_code_;
};

}  // 命名空间 rtk::core

template <>
struct std::hash<rtk::core::SignalId> {
  std::size_t operator()(const rtk::core::SignalId& id) const noexcept {
    const auto constellation = static_cast<std::size_t>(
        static_cast<std::uint8_t>(id.constellation()));
    const auto band =
        static_cast<std::size_t>(static_cast<std::uint8_t>(id.band()));
    const auto code = static_cast<std::size_t>(
        static_cast<std::uint8_t>(id.tracking_code()));
    return (constellation << 16) ^ (band << 8) ^ code;
  }
};
