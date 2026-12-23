#include "rtk/core/gnss_time.hpp"

#include <limits>
#include <stdexcept>

namespace rtk::core {
namespace {

struct NormalizedNanoseconds {
  std::int64_t carry;
  std::int32_t value;
};

NormalizedNanoseconds normalize_nanoseconds(std::int64_t nanoseconds) {
  // C++ 对负数的余数与被除数同号，因此把余数平移到半开区间 [0, 1e9)，
  // 并相应减少整秒进位，保证 GnssTime 的唯一规范表示。
  std::int64_t carry = nanoseconds / kNanosecondsPerSecond;
  std::int64_t remainder = nanoseconds % kNanosecondsPerSecond;
  if (remainder < 0) {
    remainder += kNanosecondsPerSecond;
    --carry;
  }
  return {carry, static_cast<std::int32_t>(remainder)};
}

void normalize(std::int64_t seconds, std::int64_t nanoseconds,
               std::int64_t& normalized_seconds,
               std::int32_t& normalized_nanoseconds) {
  // 即使输入为 INT64_MIN，除法和余数运算仍然安全；商足够小，
  // 因此下面的进位检查本身不会溢出。
  const auto normalized = normalize_nanoseconds(nanoseconds);

  const auto max_seconds = std::numeric_limits<std::int64_t>::max();
  const auto min_seconds = std::numeric_limits<std::int64_t>::min();
  if ((normalized.carry > 0 && seconds > max_seconds - normalized.carry) ||
      (normalized.carry < 0 && seconds < min_seconds - normalized.carry)) {
    throw std::overflow_error("GnssTime seconds overflow during normalization");
  }

  normalized_seconds = seconds + normalized.carry;
  normalized_nanoseconds = normalized.value;
}

}  // 匿名命名空间

GnssTime::GnssTime(std::int64_t seconds, std::int64_t nanoseconds) {
  normalize(seconds, nanoseconds, seconds_, nanoseconds_);
}

GpsWeekTime GnssTime::to_gps_week() const noexcept {
  std::int64_t week = seconds_ / kSecondsPerGpsWeek;
  std::int64_t seconds_of_week = seconds_ % kSecondsPerGpsWeek;
  // C++ 余数与被除数同号，而 GPS 周内秒不遵循该规则；
  // 先把负余数改为正周内秒，再将周号向下调整一周。
  // 对 GPS 纪元之前的时刻，需要对商向下取整。
  if (seconds_of_week < 0) {
    seconds_of_week += kSecondsPerGpsWeek;
    --week;
  }
  return GpsWeekTime{week, static_cast<std::int32_t>(seconds_of_week),
                     nanoseconds_};
}

GnssTime GnssTime::from_gps_week(std::int64_t week,
                                 std::int64_t seconds_of_week,
                                 std::int64_t nanoseconds) {
  if (seconds_of_week < 0 || seconds_of_week >= kSecondsPerGpsWeek) {
    throw std::invalid_argument(
        "GPS seconds-of-week must be in [0, 604800)");
  }

  const auto max_seconds = std::numeric_limits<std::int64_t>::max();
  const auto min_seconds = std::numeric_limits<std::int64_t>::min();
  const auto week_length = static_cast<std::uint64_t>(kSecondsPerGpsWeek);
  const auto sow = static_cast<std::uint64_t>(seconds_of_week);
  const auto normalized = normalize_nanoseconds(nanoseconds);
  const auto carry = normalized.carry;
  const auto max_magnitude = static_cast<std::uint64_t>(max_seconds);

  // 使用 uint64_t 运算，使唯一可表示的负端点 INT64_MIN 能够处理，
  // 且不会产生有符号中间结果溢出。
  if (week >= 0) {
    const auto magnitude = static_cast<std::uint64_t>(week);
    if (magnitude > static_cast<std::uint64_t>(max_seconds) / week_length) {
      throw std::overflow_error("GPS week conversion overflows seconds");
    }
    const auto product = magnitude * week_length;
    const auto positive_total = product + sow;
    if (positive_total > max_magnitude) {
      const auto excess = positive_total - max_magnitude;
      if (carry >= 0 || static_cast<std::uint64_t>(-carry) < excess) {
        throw std::overflow_error("GPS week conversion overflows seconds");
      }
      const auto remaining = static_cast<std::uint64_t>(-carry) - excess;
      return GnssTime(max_seconds - static_cast<std::int64_t>(remaining),
                      normalized.value);
    }
    const auto base_seconds = static_cast<std::int64_t>(positive_total);
    if ((carry > 0 && base_seconds > max_seconds - carry) ||
        (carry < 0 && base_seconds < min_seconds - carry)) {
      throw std::overflow_error("GPS week conversion overflows seconds");
    }
    return GnssTime(base_seconds + carry, normalized.value);
  }

  // 即使 week 为 INT64_MIN，-(week + 1) 仍然安全；随后加一即可得到
  // week 的无符号绝对值，整个过程不会发生有符号溢出。
  const auto magnitude = static_cast<std::uint64_t>(-(week + 1)) + 1;
  if (magnitude > std::numeric_limits<std::uint64_t>::max() / week_length) {
    throw std::overflow_error("GPS week conversion overflows seconds");
  }
  const auto product = magnitude * week_length;
  const auto negative_magnitude = product - sow;
  constexpr auto min_magnitude = std::uint64_t{1} << 63;
  if (negative_magnitude > min_magnitude) {
    const auto excess = negative_magnitude - min_magnitude;
    if (carry <= 0 || static_cast<std::uint64_t>(carry) < excess) {
      throw std::overflow_error("GPS week conversion overflows seconds");
    }
    return GnssTime(min_seconds +
                        static_cast<std::int64_t>(carry) -
                        static_cast<std::int64_t>(excess),
                    normalized.value);
  }
  const auto base_seconds = negative_magnitude == min_magnitude
                                ? min_seconds
                                : -static_cast<std::int64_t>(negative_magnitude);
  if ((carry > 0 && base_seconds > max_seconds - carry) ||
      (carry < 0 && base_seconds < min_seconds - carry)) {
    throw std::overflow_error("GPS week conversion overflows seconds");
  }
  return GnssTime(base_seconds + carry, normalized.value);
}

}  // 命名空间 rtk::core
