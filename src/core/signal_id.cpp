#include "rtk/core/signal_id.hpp"

#include <stdexcept>

namespace rtk::core {

SignalId::SignalId(Constellation constellation, FrequencyBand band,
                   TrackingCode tracking_code)
    : constellation_(constellation), band_(band), tracking_code_(tracking_code) {
  // Unknown 作为协议解析层的缺省值，不允许进入核心模型；核心键必须三字段完整。
  if (constellation == Constellation::Unknown) {
    throw std::invalid_argument("SignalId requires a constellation");
  }
  if (band == FrequencyBand::Unknown) {
    throw std::invalid_argument("SignalId requires a frequency band");
  }
  if (tracking_code == TrackingCode::Unknown) {
    throw std::invalid_argument("SignalId requires a tracking code");
  }
}

}  // 命名空间 rtk::core
