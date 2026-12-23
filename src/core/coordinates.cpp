#include "rtk/core/coordinates.hpp"

#include <cmath>
#include <stdexcept>

namespace rtk::core {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kLatitudeTolerance = 1.0e-14;
constexpr int kMaximumIterations = 32;
constexpr double kMinimumEcefRadiusM = 1000.0;
constexpr double kMinimumAcceptedHeightM = -1.0e6;

void validate_geodetic(const Geodetic& geodetic) {
  if (!std::isfinite(geodetic.latitude_rad) ||
      !std::isfinite(geodetic.longitude_rad) ||
      !std::isfinite(geodetic.height_m)) {
    throw std::invalid_argument("WGS84 geodetic coordinates must be finite");
  }
  if (geodetic.latitude_rad < -kPi / 2.0 ||
      geodetic.latitude_rad > kPi / 2.0) {
    throw std::invalid_argument("WGS84 latitude must be in [-pi/2, pi/2]");
  }
  if (geodetic.height_m < kMinimumAcceptedHeightM) {
    throw std::invalid_argument(
        "WGS84 height is too deep inside the ellipsoid for navigation use");
  }
}

void validate_ecef(const Ecef& ecef) {
  if (!ecef.allFinite()) {
    throw std::invalid_argument("ECEF coordinates must be finite");
  }
  const double radius = std::hypot(std::hypot(ecef.x(), ecef.y()), ecef.z());
  if (!std::isfinite(radius)) {
    throw std::invalid_argument("ECEF radius must be finite");
  }
  if (radius <= kMinimumEcefRadiusM) {
    throw std::invalid_argument(
        "ECEF point is too close to the geocentre for a unique ENU/geodetic "
        "interpretation");
  }
}

double prime_vertical_radius(double sin_lat) {
  // N(phi) 是卯酉圈曲率半径，用于把大地纬度/高程映射到椭球面法线。
  return kWgs84SemiMajorAxisM /
         std::sqrt(1.0 - kWgs84FirstEccentricitySquared * sin_lat * sin_lat);
}

}  // 匿名命名空间

Ecef geodetic_to_ecef(const Geodetic& geodetic) {
  validate_geodetic(geodetic);

  const double sin_lat = std::sin(geodetic.latitude_rad);
  const double cos_lat = std::cos(geodetic.latitude_rad);
  const double sin_lon = std::sin(geodetic.longitude_rad);
  const double cos_lon = std::cos(geodetic.longitude_rad);
  const double n = prime_vertical_radius(sin_lat);
  // WGS84 椭球参数方程：X/Y 使用 (N+h)cos(phi)，Z 使用
  // (N(1-e²)+h)sin(phi)，全部坐标分量单位为米。

  const double x = (n + geodetic.height_m) * cos_lat * cos_lon;
  const double y = (n + geodetic.height_m) * cos_lat * sin_lon;
  const double z = (n * (1.0 - kWgs84FirstEccentricitySquared) +
                   geodetic.height_m) *
                  sin_lat;
  const Ecef result{x, y, z};
  if (!result.allFinite()) {
    throw std::overflow_error(
        "WGS84 geodetic coordinates produce non-finite ECEF coordinates");
  }
  const double radius = std::hypot(std::hypot(result.x(), result.y()), result.z());
  if (radius <= kMinimumEcefRadiusM) {
    throw std::invalid_argument(
        "WGS84 geodetic coordinates place the point too close to the "
        "geocentre");
  }
  return result;
}

Geodetic ecef_to_geodetic(const Ecef& ecef) {
  validate_ecef(ecef);

  const double p = std::hypot(ecef.x(), ecef.y());
  if (p == 0.0) {
    // 旋转轴上的经度没有定义；按文档约定取零，以保证结果确定。
    // 该分支在两极附近同样保持数值稳定。
    const double latitude = ecef.z() > 0.0 ? kPi / 2.0 : -kPi / 2.0;
    const double height = std::abs(ecef.z()) - kWgs84SemiMinorAxisM;
    if (!std::isfinite(height) || height < kMinimumAcceptedHeightM) {
      throw std::invalid_argument(
          "ECEF point is too deep inside the WGS84 ellipsoid");
    }
    return Geodetic{latitude, 0.0, height};
  }

  const double longitude = std::atan2(ecef.y(), ecef.x());
  // 以纬度为迭代变量，利用椭球法线方程逐次更新；该迭代不依赖平台地理库。
  double latitude = std::atan2(
      ecef.z(), p * (1.0 - kWgs84FirstEccentricitySquared));
  bool converged = false;
  for (int iteration = 0; iteration < kMaximumIterations; ++iteration) {
    const double sin_lat = std::sin(latitude);
    const double n = prime_vertical_radius(sin_lat);
    const double next_lat = std::atan2(
        ecef.z() + kWgs84FirstEccentricitySquared * n * sin_lat, p);
    if (!std::isfinite(next_lat)) {
      throw std::runtime_error("WGS84 ECEF-to-geodetic iteration became non-finite");
    }
    if (std::abs(next_lat - latitude) <= kLatitudeTolerance) {
      latitude = next_lat;
      converged = true;
      break;
    }
    latitude = next_lat;
  }
  if (!converged) {
    throw std::runtime_error(
        "WGS84 ECEF-to-geodetic iteration failed to converge");
  }

  const double sin_lat = std::sin(latitude);
  const double cos_lat = std::cos(latitude);
  // 投影到椭球法线方向，避免使用 p/cos(latitude) 和 z/sin(latitude)。
  // 这两种除法会在极点附近放大角度舍入误差。椭球面的投影长度为
  // a * sqrt(1 - e² sin²(latitude))。
  const double height = p * cos_lat + ecef.z() * sin_lat -
                        kWgs84SemiMajorAxisM *
                            std::sqrt(1.0 -
                                      kWgs84FirstEccentricitySquared *
                                          sin_lat * sin_lat);
  const Geodetic result{latitude, longitude, height};
  if (!std::isfinite(result.latitude_rad) ||
      !std::isfinite(result.longitude_rad) ||
      !std::isfinite(result.height_m)) {
    throw std::runtime_error(
        "WGS84 ECEF-to-geodetic produced a non-finite result");
  }
  if (height < kMinimumAcceptedHeightM) {
    throw std::invalid_argument(
        "ECEF point is too deep inside the WGS84 ellipsoid");
  }
  return result;
}

Eigen::Matrix3d ecef_to_enu_rotation(const Geodetic& origin) {
  validate_geodetic(origin);
  const double sin_lat = std::sin(origin.latitude_rad);
  const double cos_lat = std::cos(origin.latitude_rad);
  const double sin_lon = std::sin(origin.longitude_rad);
  const double cos_lon = std::cos(origin.longitude_rad);

  // 矩阵每一行分别是 East、North、Up 在 ECEF 中的单位基向量。
  Eigen::Matrix3d rotation;
  rotation << -sin_lon, cos_lon, 0.0,
      -sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat,
      cos_lat * cos_lon, cos_lat * sin_lon, sin_lat;
  return rotation;
}

Eigen::Matrix3d ecef_to_enu_rotation(const Ecef& origin_ecef) {
  return ecef_to_enu_rotation(ecef_to_geodetic(origin_ecef));
}

Enu ecef_to_enu(const Ecef& target_ecef, const Geodetic& origin) {
  return ecef_to_enu(target_ecef, geodetic_to_ecef(origin), origin);
}

Enu ecef_to_enu(const Ecef& target_ecef, const Ecef& origin_ecef,
                const Geodetic& origin_geodetic) {
  validate_ecef(target_ecef);
  validate_ecef(origin_ecef);
  const Eigen::Matrix3d rotation = ecef_to_enu_rotation(origin_geodetic);
  const Enu result = rotation * (target_ecef - origin_ecef);
  if (!result.allFinite()) {
    throw std::overflow_error("ECEF-to-ENU produced non-finite coordinates");
  }
  return result;
}

Ecef enu_to_ecef(const Enu& enu, const Geodetic& origin) {
  return enu_to_ecef(enu, geodetic_to_ecef(origin), origin);
}

Ecef enu_to_ecef(const Enu& enu, const Ecef& origin_ecef,
                 const Geodetic& origin_geodetic) {
  if (!enu.allFinite()) {
    throw std::invalid_argument("ENU coordinates must be finite");
  }
  validate_ecef(origin_ecef);
  const Eigen::Matrix3d rotation = ecef_to_enu_rotation(origin_geodetic);
  const Ecef result = origin_ecef + rotation.transpose() * enu;
  if (!result.allFinite()) {
    throw std::overflow_error("ENU-to-ECEF produced non-finite coordinates");
  }
  return result;
}

}  // 命名空间 rtk::core
