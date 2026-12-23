#pragma once

#include <Eigen/Core>

namespace rtk::core {

/** WGS84 椭球大地坐标；纬度/经度为弧度，高程为相对椭球面的米数。 */
struct Geodetic {
  double latitude_rad;
  double longitude_rad;
  double height_m;
};

using Ecef = Eigen::Vector3d;
using Enu = Eigen::Vector3d;

// Ecef 的分量顺序为 (X,Y,Z)，原点位于地心，轴与 WGS84 地固坐标系一致；
// Enu 的分量顺序为 (East, North, Up)，表示局部切平面向量而非绝对坐标点。

inline constexpr double kWgs84SemiMajorAxisM = 6378137.0;
inline constexpr double kWgs84InverseFlattening = 298.257223563;
inline constexpr double kWgs84Flattening = 1.0 / kWgs84InverseFlattening;
inline constexpr double kWgs84FirstEccentricitySquared =
    kWgs84Flattening * (2.0 - kWgs84Flattening);
inline constexpr double kWgs84SemiMinorAxisM =
    kWgs84SemiMajorAxisM * (1.0 - kWgs84Flattening);

/** 将 WGS84 大地坐标转换为 ECEF (X, Y, Z)，单位为米。
 *
 * 非有限输入、纬度超出 [-pi/2, pi/2] 或导航高程低于椭球面 1000 km 以上时，
 * 抛出 std::invalid_argument；有限输入无法产生有限 ECEF 坐标时，
 * 抛出 std::overflow_error。
 */
Ecef geodetic_to_ecef(const Geodetic& geodetic);

/** 将 ECEF (X, Y, Z) 坐标（单位为米）转换为 WGS84 大地坐标。
 *
 * 精确极点的大地经度定义为零。非有限点、距地心不超过 1000 m 的点以及
 * 深入椭球内部的点均以 std::invalid_argument 拒绝。未达到迭代容差时，
 * 抛出 std::runtime_error，不返回不可信结果。
 */
Geodetic ecef_to_geodetic(const Ecef& ecef);

/** 返回将 ECEF 增量映射到当地 East/North/Up 坐标的旋转矩阵。 */
Eigen::Matrix3d ecef_to_enu_rotation(const Geodetic& origin);

/** 使用 ecef_to_geodetic 从 ECEF 原点推导 ENU 旋转矩阵。 */
Eigen::Matrix3d ecef_to_enu_rotation(const Ecef& origin_ecef);

/** 将目标 ECEF 点减去大地坐标原点的 ECEF 位置后转换为 ENU 增量。 */
Enu ecef_to_enu(const Ecef& target_ecef, const Geodetic& origin);

/** 使用明确的 ECEF 原点和原点大地坐标，将目标 ECEF 点转换为 ENU 坐标。
 * 大地坐标仅提供方向，ECEF 坐标提供平移原点。
 */
Enu ecef_to_enu(const Ecef& target_ecef, const Ecef& origin_ecef,
                const Geodetic& origin_geodetic);

/** 将以大地坐标原点为切点的 ENU 增量旋转回 ECEF；返回值仍为绝对 ECEF 点。 */
Ecef enu_to_ecef(const Enu& enu, const Geodetic& origin);

/** 使用明确的原点平移和大地坐标方向，将 ENU 向量转换回 ECEF。
 */
Ecef enu_to_ecef(const Enu& enu, const Ecef& origin_ecef,
                 const Geodetic& origin_geodetic);

}  // 命名空间 rtk::core
