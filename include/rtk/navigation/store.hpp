#pragma once

#include "rtk/navigation/ephemeris.hpp"
#include <cstddef>
#include <limits>
#include <map>
#include <memory>
#include <vector>

namespace rtk::navigation {

/// 星历选择结果状态：Selected 表示已返回快照，另外两种表示没有可用记录。
enum class SelectionStatus { Selected, MissingSatellite, NoEligibleEphemeris };
struct RejectionCounts {
    std::size_t signal = 0;        // 不支持请求信号
    std::size_t not_available = 0; // available_at 晚于 available_before 或来源序号超过上限
    std::size_t health = 0;        // 健康状态不允许传播
    std::size_t expired = 0;       // 查询时刻超出广播拟合半区间
};
/// 一次导航选择的快照及按固定门槛顺序统计的淘汰原因。
struct EphemerisSelection {
    SelectionStatus status = SelectionStatus::MissingSatellite;
    std::shared_ptr<const BroadcastEphemeris> ephemeris;
    // 每条被拒记录只计入按以下顺序遇到的第一个失败门槛：信号、可用性、健康状态、
    // 年龄。没有计数表示候选记录符合条件。
    RejectionCounts rejected;
};

/// 显式有界的多版本存储，由单线程独占。
/// insert 会复制为不可变快照；每颗卫星最多保存 versions_per_satellite 条记录，
/// 卫星总数最多为 max_satellites。容量耗尽抛出异常，禁止静默淘汰；清理策略由
/// 上层引擎生命周期负责。
class NavigationStore {
public:
    explicit NavigationStore(std::size_t versions_per_satellite = 32,
                             std::size_t max_satellites = 128);
    /// 校验并插入一条星历；record_id 为空或重复、容量超限时抛出异常。
    void insert(const BroadcastEphemeris& ephemeris);
    /// 按信号、可用时刻、健康状态和拟合年龄选择最合适的广播快照。
    /// max_source_sequence 用于重放/审计时限制可见的来源序号。
    EphemerisSelection select(const core::SatelliteId& satellite,
                              const core::SignalId& signal,
                              const core::GnssTime& transmit_time,
                              const core::GnssTime& available_before,
                              std::uint64_t max_source_sequence = std::numeric_limits<std::uint64_t>::max()) const;
    /// 在基站和流动站两个发射时刻上寻找同一条可用星历，确保两站传播使用
    /// 相同的记录身份；任一时刻不满足门槛则不返回部分结果。
    EphemerisSelection select_common(const core::SatelliteId& satellite,
                                     const core::SignalId& signal,
                                     const core::GnssTime& base_transmit_time,
                                     const core::GnssTime& rover_transmit_time,
                                     const core::GnssTime& available_before,
                                     std::uint64_t max_source_sequence = std::numeric_limits<std::uint64_t>::max()) const;
    /// 返回当前存储的所有星历版本记录数。
    std::size_t size() const noexcept;
    /// 按 record_id 查询是否已存储过该源记录。
    bool has_record(const std::string& record_id) const noexcept;
    /// Explicit realtime policy: retain the last N arrivals per satellite; held snapshots stay valid.
    void retain_latest_versions(std::size_t count);
private:
    std::size_t versions_per_satellite_;
    std::size_t max_satellites_;
    std::map<core::SatelliteId, std::vector<std::shared_ptr<const BroadcastEphemeris>>> records_;
};

}  // 命名空间 rtk::navigation
