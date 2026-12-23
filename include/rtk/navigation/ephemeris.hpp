#pragma once

#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"
#include "rtk/core/signal_id.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rtk::navigation {

/// 广播电文族；传播公式和时间字段解释由该值决定。
enum class NavigationMessage { GpsLnav, BdsD1, BdsD2, GalileoInav };
/// 轨道类别元数据。必须由已认证来源提供，禁止仅凭 PRN 范围推断。
enum class OrbitClass { Meo, Igso, Geo };
/// 星历健康状态；Unknown 不等价于 Healthy，选择器会按策略单独处理。
enum class Health { Unknown, Healthy, Unhealthy };

/// 一条广播开普勒星历及其来源、适用范围和钟差参数。
/// 所有时刻均为完整连续 GPST；角度为弧度，长度为米，时间率为秒或秒/秒。
/// BDS 传播公式所需的原生 BDT 周内 toe 必须通过 core::to_bdt_week 从连续时刻
/// 推导，不能把 GPST 周内秒直接代入 BDS 升交点方程。
struct BroadcastEphemeris {
    explicit BroadcastEphemeris(core::SatelliteId id) : satellite(id) {}
    core::SatelliteId satellite;
    core::GnssTime toe;
    core::GnssTime toc;
    core::GnssTime available_at;  // GPST 事件可用时刻；选择时要求它不晚于 available_before
    NavigationMessage message = NavigationMessage::GpsLnav;
    OrbitClass orbit = OrbitClass::Meo;
    Health health = Health::Unknown;
    std::uint32_t orbit_issue = 0;
    std::uint32_t clock_issue = 0;
    std::uint64_t source_sequence = 0;
    std::string record_id;  // 唯一源记录身份；用于去重和选择结果追踪
    std::string source;     // 记录来源标识，仅作审计元数据，不改变传播公式
    std::vector<core::SignalId> supported_signals;  // 该记录可服务的信号集合
    std::optional<double> accuracy_m;  // 广播用户测距精度指标，单位米
    // 已解码或已知的完整广播拟合区间。nullopt 使用保守边界：GPS 为 +/-7200 s，
    // BDS 为 +/-3600 s（不是通用 ICD 拟合规则）。
    std::optional<double> fit_interval_s;
    double sqrt_a_m_sqrt = 0.0;       // 半长轴平方根，sqrt(m)
    double eccentricity = 0.0;        // 无量纲偏心率
    double inclination_rad = 0.0;     // toe 时刻轨道倾角，rad
    double inclination_rate_rad_s = 0.0;  // 倾角变化率，rad/s
    double ascending_node_rad = 0.0;  // 广播参考历元（通常为 toe）处的升交点经度 Omega0，rad
    double ascending_node_rate_rad_s = 0.0;  // 升交点变化率，rad/s
    double argument_of_perigee_rad = 0.0;  // 近地点幅角，rad
    double mean_anomaly_rad = 0.0;      // toe 时刻平近点角，rad
    double delta_mean_motion_rad_s = 0.0;  // 相对平均运动改正，rad/s
    double cuc_rad = 0.0;              // 纬度幅角余弦改正，rad
    double cus_rad = 0.0;              // 纬度幅角正弦改正，rad
    double crc_m = 0.0;                // 轨道半径余弦改正，m
    double crs_m = 0.0;                // 轨道半径正弦改正，m
    double cic_rad = 0.0;              // 倾角余弦改正，rad
    double cis_rad = 0.0;              // 倾角正弦改正，rad
    double af0_s = 0.0;                // 卫星钟偏差多项式常数项，s
    double af1_s_s = 0.0;              // 卫星钟偏差一阶项，s/s
    double af2_s_s2 = 0.0;             // 卫星钟偏差二阶项，s/s²
    // 保留与信号相关的群延迟，传播钟差计算不在此处扣除。
    std::optional<double> tgd1_s;     // 第一相关码相对参考码的群延迟，s
    std::optional<double> tgd2_s;     // 第二相关码群延迟，s（Galileo I/NAV 为 BGD E5b/E1）

    /// 第一频码相对于本电文钟差参考的群延迟。
    [[nodiscard]] std::optional<double> first_code_group_delay_s() const noexcept {
      return message == NavigationMessage::GalileoInav ? tgd2_s : tgd1_s;
    }
};

/// 仅校验广播数值参数的有限性和物理范围，不赋予或推断轨道类别。
void validate_ephemeris_parameters(const BroadcastEphemeris& ephemeris);
/// 校验星历的元数据组合、必需字段有限性和物理范围。
/// 元数据不受支持、参数非有限或超出允许范围时抛出 std::invalid_argument；该函数
/// 不负责判断观测时刻是否落在拟合区间，也不把 Unknown 健康状态认证为可用。
void validate_ephemeris(const BroadcastEphemeris& ephemeris);
/// 返回该星历的半拟合区间（秒）；未提供 fit_interval_s 时按消息类型采用保守默认值。
double ephemeris_half_span_s(const BroadcastEphemeris& ephemeris);

}  // 命名空间 rtk::navigation
