#include "rtk/core/time_system.hpp"

#include <array>
#include <limits>
#include <stdexcept>

namespace rtk::core {
namespace {
constexpr std::int64_t kBdtEpochInGpst = 1356LL * kSecondsPerGpsWeek + 14;
constexpr std::int64_t kSecondsPerDay = 86400;
constexpr bool leap_year(int year) {
    return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}
int month_days(int year, int month) {
    constexpr std::array<int, 12> days{31,28,31,30,31,30,31,31,30,31,30,31};
    return days.at(static_cast<std::size_t>(month - 1)) + (month == 2 && leap_year(year) ? 1 : 0);
}
void validate_calendar(const CivilTime& time, bool allow_leap) {
    if (time.year < 1980 || time.year > 2100 || time.month < 1 || time.month > 12 ||
        time.day < 1 || time.day > month_days(time.year, time.month) ||
        time.hour < 0 || time.hour > 23 || time.minute < 0 || time.minute > 59 ||
        time.second < 0 || time.second > (allow_leap ? 60 : 59) ||
        time.nanoseconds < 0 || time.nanoseconds >= kNanosecondsPerSecond) {
        throw std::invalid_argument("Invalid Gregorian calendar fields (1980..2100)");
    }
}
// 使用整数日历累加，避免浮点 MJD 和平台时区 API 带来的差异；返回值以
// GPS 纪元 1980-01-06 00:00:00 为零点，且不携带 UTC 闰秒偏移。
std::int64_t calendar_seconds(const CivilTime& time) {
    std::int64_t days = -5;  // 1980-01-01 比 GPS 纪元早五天。
    for (int year = 1980; year < time.year; ++year) days += leap_year(year) ? 366 : 365;
    for (int month = 1; month < time.month; ++month) days += month_days(time.year, month);
    days += time.day - 1;
    return days * kSecondsPerDay + time.hour * 3600 + time.minute * 60 + time.second;
}

struct LeapEntry { CivilTime effective_utc; int gps_minus_utc; };
// 数据依据 IERS Leap_Second.dat、Bulletin C 72（2026 年 7 月）。
// gps_minus_utc 表示该 UTC 生效时刻之后 GPST-UTC 的整数秒差；GPST = TAI - 19 s。
constexpr std::array<LeapEntry, 19> kLeaps{{
    {{1980,1,6},0}, {{1981,7,1},1}, {{1982,7,1},2}, {{1983,7,1},3},
    {{1985,7,1},4}, {{1988,1,1},5}, {{1990,1,1},6}, {{1991,1,1},7},
    {{1992,7,1},8}, {{1993,7,1},9}, {{1994,7,1},10}, {{1996,1,1},11},
    {{1997,7,1},12}, {{1999,1,1},13}, {{2006,1,1},14}, {{2009,1,1},15},
    {{2012,7,1},16}, {{2015,7,1},17}, {{2017,1,1},18}
}};
constexpr CivilTime kExpiry{2027,6,28};  // 当前表覆盖的 UTC 独占上界（不含该时刻）。
}  // 匿名命名空间

double seconds_between(const GnssTime& later, const GnssTime& earlier) noexcept {
    const auto ls = later.seconds();
    const auto es = earlier.seconds();
    const double whole = ls >= es
        ? static_cast<double>(static_cast<std::uint64_t>(ls) - static_cast<std::uint64_t>(es))
        : -static_cast<double>(static_cast<std::uint64_t>(es) - static_cast<std::uint64_t>(ls));
    return whole + static_cast<double>(later.nanoseconds() - earlier.nanoseconds()) / 1e9;
}

GnssTime shift_seconds(const GnssTime& time, std::int64_t seconds) {
    if ((seconds > 0 && time.seconds() > std::numeric_limits<std::int64_t>::max() - seconds) ||
        (seconds < 0 && time.seconds() < std::numeric_limits<std::int64_t>::min() - seconds)) {
        throw std::overflow_error("Time shift overflows int64 seconds");
    }
    return GnssTime(time.seconds() + seconds, time.nanoseconds());
}
GnssTime from_bdt_week(std::int64_t week, std::int64_t seconds_of_week, std::int64_t nanoseconds) {
    // BDT 纪元比 GPS 纪元晚 1356 周加 14 s；内部统一存储为连续 GPST 秒。
    return shift_seconds(GnssTime::from_gps_week(week, seconds_of_week, nanoseconds), kBdtEpochInGpst);
}
BdtWeekTime to_bdt_week(const GnssTime& time) {
    // 先减去 BDT 纪元偏移，再复用完整 GPS 周拆分逻辑，保证负时刻也能规范化。
    const auto week = shift_seconds(time, -kBdtEpochInGpst).to_gps_week();
    return {week.week, week.seconds_of_week, week.nanoseconds};
}
GnssTime from_gpst_calendar(const CivilTime& calendar) {
    validate_calendar(calendar, false);
    return GnssTime(calendar_seconds(calendar), calendar.nanoseconds);
}
CivilTime to_gpst_calendar(const GnssTime& time) {
    // 日历逆变换只处理整秒；GnssTime 的规范化纳秒直接原样带回结果。
    const auto seconds = time.seconds();
    const auto maximum = calendar_seconds(CivilTime{2100,12,31,23,59,59});
    if (seconds < -5 * kSecondsPerDay || seconds > maximum) {
        throw std::out_of_range("Calendar time outside 1980..2100");
    }
    auto remaining = seconds + 5 * kSecondsPerDay;
    auto days = remaining / kSecondsPerDay;
    remaining %= kSecondsPerDay;
    int year = 1980;
    while (days >= (leap_year(year) ? 366 : 365)) {
        days -= leap_year(year) ? 366 : 365;
        ++year;
    }
    int month = 1;
    while (days >= month_days(year, month)) days -= month_days(year, month++);
    return {year, month, static_cast<int>(days) + 1,
            static_cast<int>(remaining / 3600), static_cast<int>((remaining % 3600) / 60),
            static_cast<int>(remaining % 60), time.nanoseconds()};
}
GnssTime from_utc(const CivilTime& utc) {
    validate_calendar(utc, true);
    const auto seconds = calendar_seconds(utc);
    if (seconds < 0 || seconds >= calendar_seconds(kExpiry)) {
        throw std::out_of_range("UTC outside bundled leap-second table coverage");
    }
    if (utc.second == 60) {
        // 闰秒标签映射到下一次 UTC 正常时刻之前的连续 GPST 秒，采用转变前的偏移。
        if (utc.hour != 23 || utc.minute != 59) throw std::invalid_argument("Invalid leap second label");
        for (std::size_t index = 1; index < kLeaps.size(); ++index) {
            if (seconds == calendar_seconds(kLeaps[index].effective_utc)) {
                return GnssTime(seconds + kLeaps[index - 1].gps_minus_utc, utc.nanoseconds);
            }
        }
        throw std::invalid_argument("Leap second absent from bundled table");
    }
    int offset = 0;
    for (const auto& entry : kLeaps) {
        if (seconds < calendar_seconds(entry.effective_utc)) break;
        offset = entry.gps_minus_utc;
    }
    return GnssTime(seconds + offset, utc.nanoseconds);
}
CivilTime to_utc(const GnssTime& time) {
    const auto seconds = time.seconds();
    if (seconds < 0 || seconds >= calendar_seconds(kExpiry) + kLeaps.back().gps_minus_utc) {
        throw std::out_of_range("GPST outside bundled leap-second table coverage");
    }
    int offset = 0;
    // 检查每个生效边界；transition - 1 是 UTC 闰秒在连续 GPST 轴上的位置。
    for (std::size_t index = 1; index < kLeaps.size(); ++index) {
        const auto boundary = calendar_seconds(kLeaps[index].effective_utc);
        const auto transition = boundary + kLeaps[index].gps_minus_utc;
        if (seconds == transition - 1) {
            auto result = to_gpst_calendar(GnssTime(boundary - 1, time.nanoseconds()));
            result.second = 60;
            return result;
        }
        if (seconds < transition) break;
        offset = kLeaps[index].gps_minus_utc;
    }
    return to_gpst_calendar(shift_seconds(time, -offset));
}
std::string_view leap_second_table_version() noexcept { return "IERS-Bulletin-C72-2026-07"; }
CivilTime leap_second_table_expiry_utc() noexcept { return kExpiry; }

}  // 命名空间 rtk::core
