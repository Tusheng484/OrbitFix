#pragma once

#include "rtk/core/satellite_id.hpp"
#include "rtk/models/double_difference.hpp"
#include "rtk/quality/arc_tracker.hpp"

#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::quality {

enum class ReferenceAction {
  Keep,
  Change,
  ResetGroup
};

inline std::string_view to_string(ReferenceAction action) noexcept {
  switch (action) {
    case ReferenceAction::Keep: return "keep";
    case ReferenceAction::Change: return "change";
    case ReferenceAction::ResetGroup: return "reset_group";
  }
  return "unknown";
}

struct ReferenceDecision {
  ReferenceAction action = ReferenceAction::Keep; // 本历元对参考星的动作
  std::optional<core::SatelliteId> current;       // 动作后的参考星；ResetGroup 可能同时携带新参考星
  std::optional<core::SatelliteId> previous;      // 动作前参考星
  std::string reason;                              // 可审计的决策原因
  double current_elevation_rad = 0.0;              // 当前参考星高度角，rad
  std::uint32_t consecutive_superior_epochs = 0;  // 候选连续占优计数
};

struct ReferenceSelectorConfig {
  double min_elevation_rad = 10.0 * 3.14159265358979323846 / 180.0;        // 最低高度角，rad
  double hysteresis_elevation_rad = 5.0 * 3.14159265358979323846 / 180.0; // 切换所需的高度角优势，rad
  std::size_t hysteresis_epochs = 3;                                        // 连续满足优势条件的历元数
};

class ReferenceSelector {
 public:
  explicit ReferenceSelector(ReferenceSelectorConfig config = {});

  /**
   * 根据双站质量评估结果与几何行，做出确定性基准星选择与滞回决策。
   * 候选星必须在两站两频载波相位均有效、半周已知且处于连续活动弧；合格候选
   * 按高度角降序、卫星标识升序确定性排序；当前参考星仍合格时，候选切换需满足
   * 滞回历元数，当前参考星失效时则立即切换。
   */
  std::optional<ReferenceDecision> select(
      const QualityEpoch& base_quality,
      const QualityEpoch& rover_quality,
      const std::vector<models::StationSignalRow>& geometry_rows);

  /** 按指定双差组选择参考星；仅接受与组内双频定义严格一致的信号记录。 */
  std::optional<ReferenceDecision> select(
      const QualityEpoch& base_quality,
      const QualityEpoch& rover_quality,
      const std::vector<models::StationSignalRow>& geometry_rows,
      const models::DdGroupKey& group);

  /**
   * 重置参考星选择器状态。
   */
  void reset();

  std::optional<core::SatelliteId> current_reference() const noexcept {
    return current_ref_;
  }

 private:
  ReferenceSelectorConfig config_;
  std::optional<core::SatelliteId> current_ref_;
  std::optional<core::SatelliteId> superior_candidate_;
  std::size_t superior_epochs_count_ = 0;
};

using GroupReferenceDecisions = std::map<models::DdGroupKey, ReferenceDecision>;

/** 每个双差组持有独立滞回状态的参考星选择器，避免不同偏差组共享切换计数。 */
class GroupedReferenceSelector {
 public:
  explicit GroupedReferenceSelector(ReferenceSelectorConfig config = {});

  GroupReferenceDecisions select(
      const QualityEpoch& base_quality,
      const QualityEpoch& rover_quality,
      const std::vector<models::StationSignalRow>& geometry_rows);

  void reset();

  [[nodiscard]] models::GroupReferences current_references() const;

 private:
  ReferenceSelectorConfig config_;
  std::map<models::DdGroupKey, ReferenceSelector> selectors_;
};

}  // namespace rtk::quality
