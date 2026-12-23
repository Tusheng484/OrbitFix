#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/float_wls.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/estimation/state_layout.hpp"
#include "rtk/models/double_difference.hpp"
#include "rtk/navigation/store.hpp"
#include "rtk/quality/arc_tracker.hpp"
#include "rtk/quality/reference_selector.hpp"
#include "rtk/sync/epoch_pairer.hpp"

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::estimation {

struct FilterStepDiagnostics {
  /** 本次调用的事务动作，例如初始化、测量更新、重置或回滚。 */
  std::string action = "none";
  std::size_t state_dim = 0;
  std::size_t num_ambiguities = 0;
  double nis = 0.0;
  double nis_threshold = 0.0;
  int measurement_dof = 0;
  double code_rms_m = 0.0;
  double phase_rms_m = 0.0;
  std::optional<core::SatelliteId> reference_sat;
  std::vector<models::DdRowId> excluded_rows;
};

class FloatFilter {
 public:
  explicit FloatFilter(const engine::SolveConfig& config);

  /**
   * 处理一对双站同步观测历元的滤波更新事务。
   *
   * @param pair 双站同步历元对
   * @param store 星历库
   * @param base_quality 基准站质量与弧追踪评估
   * @param rover_quality 流动站质量与弧追踪评估
   * @param reference_decision 基准星决策（若为空则自动评估或沿用）
   * @param rover_seed 流动站初值坐标
   * @return 定位解 Solution
   *
   * 一次调用先构造候选状态，再执行时间预测、参考星/弧段维护和测量更新；
   * 测量候选未通过时不会提交该候选。遇到长间隔、参考弧失效等必须重建
   * 状态的情况，函数会按实现策略显式重置并重新走当前历元的初始化路径。
   */
  Solution process(
      const sync::EpochPair& pair,
      const navigation::NavigationStore& store,
      const quality::QualityEpoch& base_quality,
      const quality::QualityEpoch& rover_quality,
      const std::optional<quality::ReferenceDecision>& reference_decision = std::nullopt,
      const core::Ecef& rover_seed = core::Ecef::Zero());

  /**
   * 基于预组织几何观测行的处理重载（用于单元测试与算法独立验证）。
   */
  Solution process(
      const std::vector<models::StationSignalRow>& geometry_rows,
      const core::GnssTime& epoch_time,
      const core::Ecef& base_pos,
      const quality::QualityEpoch& base_quality,
      const quality::QualityEpoch& rover_quality,
      const std::optional<quality::ReferenceDecision>& reference_decision = std::nullopt,
      const core::Ecef& rover_seed = core::Ecef::Zero(),
      const std::string& base_coord_id = "base_coord");

  /** 使用调用方给出的完整分组参考决策处理多系统历元。
   * 参考星切换会同步变换模糊度和残余电离层状态，并保留完整协方差交叉项。
   */
  Solution process(
      const std::vector<models::StationSignalRow>& geometry_rows,
      const core::GnssTime& epoch_time,
      const core::Ecef& base_pos,
      const quality::QualityEpoch& base_quality,
      const quality::QualityEpoch& rover_quality,
      const quality::GroupReferenceDecisions& reference_decisions,
      const core::Ecef& rover_seed = core::Ecef::Zero(),
      const std::string& base_coord_id = "base_coord");

  /** 获取当前已提交 (committed) 的滤波状态快照；未初始化时返回空。 */
  std::optional<FloatState> snapshot() const;

  /** 重置滤波器内部状态并记录调用方提供的原因字符串。 */
  void reset(std::string_view reason);

  /** 滤波器当前是否处于已初始化状态。 */
  bool is_initialized() const noexcept;

  /** 获取最近一次处理步骤的诊断信息；引用在下一次调用前有效。 */
  const FilterStepDiagnostics& last_diagnostics() const noexcept;

  /** 获取最近一次处理步骤所使用的几何观测行集合；用于固定验后复算。 */
  const std::vector<models::StationSignalRow>& last_geometry_rows() const noexcept;

 private:
  engine::SolveConfig config_;
  PredictionConfig pred_config_;
  std::optional<FloatState> committed_;
  std::optional<core::GnssTime> grouped_initialization_time_;
  core::GnssTime last_seen_time_{0, 0};
  bool has_seen_epoch_ = false;
  FilterStepDiagnostics last_diag_;
  std::vector<models::StationSignalRow> last_geometry_rows_;
  quality::ReferenceSelector ref_selector_;
  quality::GroupedReferenceSelector grouped_ref_selector_;
  std::map<models::DdGroupKey, core::SatelliteId> reference_overrides_;

  Solution process_grouped(
      const std::vector<models::StationSignalRow>& geometry_rows,
      const core::GnssTime& epoch_time,
      const core::Ecef& base_pos,
      const quality::QualityEpoch& base_quality,
      const quality::QualityEpoch& rover_quality,
      const std::optional<quality::GroupReferenceDecisions>& reference_decisions,
      const core::Ecef& rover_seed,
      const std::string& base_coord_id);
};

}  // namespace rtk::estimation
