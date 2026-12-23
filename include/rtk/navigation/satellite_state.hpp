#pragma once

#include "rtk/navigation/ephemeris.hpp"

namespace rtk::navigation {

/// 地固参考系（ECEF）中的笛卡尔向量，分量单位为米；速度结构复用同一类型时
/// 分量单位为米/秒，由字段所在结构的语义决定。
struct EcefVector {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

/// 信号发射历元的广播状态。
///
/// 位置和速度是发射时刻的 ECEF 值。传播函数有意不应用信号飞行期间的地球自转；
/// 需要接收系位置时使用 rotate_transmit_to_receive。
struct SatelliteState {
  EcefVector position_ecef;  // 发射时刻卫星位置，m
  EcefVector velocity_ecef;  // 发射时刻卫星速度，m/s
  double clock_bias_s = 0.0; // 卫星钟相对所属卫星系统时间尺度的偏差，s
  double clock_drift_s_s = 0.0; // 上述钟偏差变化率，s/s
};

using Vec3 = EcefVector;
using SatState = SatelliteState;

/// 计算 GPS LNAV、北斗 D1 或北斗 D2 广播状态。
///
/// 历元和所有星历历元均使用连续 GPST。星历格式错误时抛出 std::invalid_argument；
/// 数据不健康、过期或数值不收敛时抛出 std::runtime_error。星历事件可用性由导航
/// 存储在传播前选择。函数不会返回部分填充的状态。
[[nodiscard]] SatelliteState compute_satellite_state(
    const BroadcastEphemeris& ephemeris, const core::GnssTime& transmit_time);

/// 面向使用既有状态对象的适配器提供的输出参数形式。
/// 仅在计算成功后才为输出参数赋值。
void compute_satellite_state(const BroadcastEphemeris& ephemeris,
                             const core::GnssTime& transmit_time,
                             SatelliteState& state);

/// 将发射时刻 ECEF 向量旋转到接收历元坐标系。
/// 旋转为 Rz(-omega_e * flight_time_s)，其中 flight_time_s 单位为秒；该函数
/// 只负责地球自转旋转，不改变输入向量的平移语义，也不处理卫星或接收机钟差。
/// 向量范数保持不变；负飞行时间将被拒绝。
[[nodiscard]] EcefVector rotate_transmit_to_receive(
    const EcefVector& position_ecef, double flight_time_s,
    core::Constellation system);

}  // 命名空间 rtk::navigation
