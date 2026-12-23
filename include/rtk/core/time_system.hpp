#pragma once

#include "rtk/core/gnss_time.hpp"
#include <cstdint>
#include <string_view>

namespace rtk::core {

struct BdtWeekTime {
    // BDT 周号相对于 BDT 纪元的完整有符号周数；不要截断为 10 bit 周号。
    std::int64_t week;
    // BDT 周内整秒，范围为 [0, kSecondsPerGpsWeek)。
    std::int32_t seconds_of_week;
    // 周内整秒之后的纳秒部分，范围为 [0, kNanosecondsPerSecond)。
    std::int32_t nanoseconds;
};

/// 返回两个连续 GPST 时刻之差（秒），结果为 later - earlier。
/// 先在整数秒域中相减，再加入纳秒差，以避免将大时间戳直接转换为
/// double 后丢失亚秒精度；该函数使用连续时间差，不执行 GNSS 周折返。
double seconds_between(const GnssTime& later, const GnssTime& earlier) noexcept;

/// 将连续 GPST 时刻平移指定的整秒数。
/// 结果仍以 GnssTime 的规范化表示返回；若秒字段溢出 int64_t，抛出
/// std::overflow_error。
GnssTime shift_seconds(const GnssTime& time, std::int64_t seconds);

/// 从完整 BDT 周号、周内秒和纳秒构造连续 GPST 时刻。
/// seconds_of_week 必须处于 [0, kSecondsPerGpsWeek)，nanoseconds 可为负值，
/// 由 GnssTime 的规范化规则吸收到相邻整秒中；输入超界或结果溢出时抛出异常。
GnssTime from_bdt_week(std::int64_t week, std::int64_t seconds_of_week,
                       std::int64_t nanoseconds = 0);

/// 将连续 GPST 时刻转换为完整 BDT 周表示；返回的周内字段始终规范化。
BdtWeekTime to_bdt_week(const GnssTime& time);

/// 公历日期时间字段。
/// year/month/day/hour/minute/second 采用通常的公历字段；nanoseconds 为
/// [0, 1e9) 内的纳秒。second == 60 只允许在内置版本闰秒表认可的 UTC
/// 正闰秒转换中出现，GPST 日历转换不接受该值。
struct CivilTime {
    int year;
    int month;
    int day;
    int hour = 0;
    int minute = 0;
    int second = 0;
    std::int32_t nanoseconds = 0;
};

/// 按 GPST 公历字段构造连续 GPST 时刻，不隐式采用 UTC 或本地时区。
/// 支持的公历年份为 1980..2100（含边界）；字段非法或结果不可表示时抛出异常。
GnssTime from_gpst_calendar(const CivilTime& calendar);
/// 将连续 GPST 时刻转换为 GPST 公历字段，返回的 second 不包含闰秒语义。
CivilTime to_gpst_calendar(const GnssTime& time);
/// 按当前内置版本闰秒表将 UTC 公历时刻转换为连续 GPST。
GnssTime from_utc(const CivilTime& utc);
/// 按当前内置版本闰秒表将连续 GPST 转换为 UTC 公历时刻；闰秒瞬间可返回 second=60。
CivilTime to_utc(const GnssTime& time);
/// 返回当前编译进程序列化的闰秒表版本标识。
std::string_view leap_second_table_version() noexcept;
/// 返回该闰秒表支持的 UTC 独占上界；上界之后的 UTC 转换不应被视为已认证。
CivilTime leap_second_table_expiry_utc() noexcept;

}  // 命名空间 rtk::core
