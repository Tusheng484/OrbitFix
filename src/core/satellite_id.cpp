#include "rtk/core/satellite_id.hpp"

#include <stdexcept>

namespace rtk::core {

SatelliteId::SatelliteId(Constellation constellation, std::uint16_t prn)
    : constellation_(constellation), prn_(prn) {
  // PRN 的具体上限由星座/导航电文校验负责；此处只保证身份不为空且 PRN 非零。
  if (constellation == Constellation::Unknown) {
    throw std::invalid_argument("SatelliteId requires a constellation");
  }
  if (prn == 0) {
    throw std::invalid_argument("SatelliteId PRN must be positive");
  }
}

}  // 命名空间 rtk::core
