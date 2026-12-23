#pragma once

#include <cstdint>

namespace rtk::core {

/// 一个 SI 秒包含的纳秒数。
inline constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
/// 一个 GPS 周包含的 SI 秒数。
inline constexpr std::int64_t kSecondsPerGpsWeek = 604'800;

/// 以距 GPS 纪元的连续秒数表示的 GPS 时刻。
///
/// 纳秒部分始终规范化到 [0, 1e9)。该类型不直接进行 UTC 转换，
/// 因为转换需要由时间模块维护的带版本闰秒表。
struct GpsWeekTime {
  std::int64_t week;
  std::int32_t seconds_of_week;
  std::int32_t nanoseconds;

  friend constexpr bool operator==(const GpsWeekTime& lhs,
                                   const GpsWeekTime& rhs) noexcept {
    return lhs.week == rhs.week &&
           lhs.seconds_of_week == rhs.seconds_of_week &&
           lhs.nanoseconds == rhs.nanoseconds;
  }
  friend constexpr bool operator!=(const GpsWeekTime& lhs,
                                   const GpsWeekTime& rhs) noexcept {
    return !(lhs == rhs);
  }
};

class GnssTime final {
 public:
  /// 构造时刻并规范化纳秒部分，包括负纳秒值。
  /// 规范化结果无法放入 int64 秒数时，抛出 std::overflow_error。
  explicit GnssTime(std::int64_t seconds = 0,
                    std::int64_t nanoseconds = 0);

  [[nodiscard]] std::int64_t seconds() const noexcept { return seconds_; }
  [[nodiscard]] std::int32_t nanoseconds() const noexcept {
    return nanoseconds_;
  }

  /// 转换为有符号完整 GPS 周和规范化的周内秒。
  /// GPS 纪元之前的时刻使用负周号与正周内字段表示，不使用模 1024 周号。
  [[nodiscard]] GpsWeekTime to_gps_week() const noexcept;

  /// 根据完整 GPS 周和周内秒构造时刻。
  /// seconds_of_week 必须位于 [0, kSecondsPerGpsWeek)；超出范围时抛出
  /// std::invalid_argument，结果无法放入 int64 秒数时抛出 std::overflow_error。
  [[nodiscard]] static GnssTime from_gps_week(
      std::int64_t week, std::int64_t seconds_of_week,
      std::int64_t nanoseconds = 0);

  friend constexpr bool operator==(const GnssTime& lhs,
                                   const GnssTime& rhs) noexcept {
    return lhs.seconds_ == rhs.seconds_ &&
           lhs.nanoseconds_ == rhs.nanoseconds_;
  }
  friend constexpr bool operator!=(const GnssTime& lhs,
                                   const GnssTime& rhs) noexcept {
    return !(lhs == rhs);
  }
  friend constexpr bool operator<(const GnssTime& lhs,
                                  const GnssTime& rhs) noexcept {
    return lhs.seconds_ < rhs.seconds_ ||
           (lhs.seconds_ == rhs.seconds_ &&
            lhs.nanoseconds_ < rhs.nanoseconds_);
  }
  friend constexpr bool operator<=(const GnssTime& lhs,
                                   const GnssTime& rhs) noexcept {
    return !(rhs < lhs);
  }
  friend constexpr bool operator>(const GnssTime& lhs,
                                  const GnssTime& rhs) noexcept {
    return rhs < lhs;
  }
  friend constexpr bool operator>=(const GnssTime& lhs,
                                   const GnssTime& rhs) noexcept {
    return !(lhs < rhs);
  }

 private:
  std::int64_t seconds_;
  std::int32_t nanoseconds_;
};

}  // 命名空间 rtk::core
