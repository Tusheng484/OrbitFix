#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/decode/events.hpp"
#include "rtk/decode/observation.hpp"

#include <memory>
#include <optional>

namespace rtk::io {

/// 输入源的统一接口；next_epoch 返回拥有型只读历元，EOF 后应持续返回空指针。
class IObservationSource {
 public:
  virtual ~IObservationSource() = default;
  [[nodiscard]] virtual const decode::StationId& station_id() const noexcept = 0;
  /// 返回近似 ECEF 坐标（米）：RINEX 可读文件头，OEM 当前只使用显式配置。
  [[nodiscard]] virtual std::optional<core::Ecef> approximate_xyz_m() const = 0;
  /// 读取下一历元；RINEX 格式错误抛异常，OEM 帧诊断计数后跳过；I/O 失败可抛异常。
  [[nodiscard]] virtual std::shared_ptr<const decode::MeasurementEpoch> next_epoch() = 0;
  /// 标记底层文件/流是否已耗尽。
  [[nodiscard]] virtual bool is_eof() const noexcept = 0;
};

}  // namespace rtk::io
