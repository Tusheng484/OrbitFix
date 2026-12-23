#pragma once

#include "rtk/ambiguity/fix_validator.hpp"
#include "rtk/ambiguity/conditional_fix.hpp"
#include "rtk/core/coordinates.hpp"
#include "rtk/decode/observation.hpp"
#include "rtk/engine/prepared_epoch.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/float_filter.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/navigation/store.hpp"
#include "rtk/quality/arc_tracker.hpp"
#include "rtk/sync/epoch_pairer.hpp"

#include <memory>
#include <optional>
#include <vector>

namespace rtk::engine {

namespace detail {

/** 从 ConditionalFix 的实际条件化列生成并行的一一对应整数/身份输出。 */
void copy_conditioned_ambiguity_output(
    estimation::Solution& solution,
    const estimation::StateLayout& layout,
    const ambiguity::ConditionalFix& fixed);

}  // namespace detail

struct MatrixAuditSnapshot {
  estimation::StateLayout layout;
  models::DdSystem system;
  std::string error;
  double ionosphere_prior_sigma_m = 0.0;
  Eigen::VectorXd state;
};

/**
 * 综合历元处理结果。
 */
struct ProcessOutcome {
  /// 配对输入成功准备后的快照；未配对输入时为空。
  std::optional<PreparedEpoch> prepared;
  /// 流动站未配对历元的诊断载体。
  std::optional<sync::Unpaired> unpaired;
  /// 基站未配对历元的诊断载体。
  std::optional<sync::UnpairedBase> unpaired_base;
  /// 当前输入可得到的最终解；失败时 status/reasons 描述原因。
  estimation::Solution solution;
  std::optional<MatrixAuditSnapshot> matrix_audit;
};

/**
 * 统一历元处理引擎（EpochProcessor）。
 *
 * 职责：
 * 1. 维护基准站与流动站独立的数值种子（base_running_seed_ 与 rover_running_seed_），绝不跨站串用。
 * 2. 对配对历元独立执行基站与流动站 SPP，获取终点站端几何与信号质量评估。
 * 3. 提取共视星、双频测距码可用集合、双频载波相位可用集合与星历版本，生成 PreparedEpoch 快照。
 * 4. 解耦基站 SPP 诊断与已知 ARP 坐标约束：基站 SPP 失败仅标记准备态为 PartialBaseFailed，
 *    只要已知基站坐标有效，下游 RTK 仍按独立条件继续执行。
 * 5. 驱动下游定位估计器（SPP, Code DD, Float WLS, Float EKF 及模糊度固定）。
 */
class EpochProcessor {
 public:
  /// 使用配置和只读导航库构造处理器；内部维护两站独立弧跟踪及可选浮点滤波状态。
  EpochProcessor(const SolveConfig& config, const navigation::NavigationStore& store);

  /// 设置下一次 SPP 迭代使用的基站 ECEF 初值（米）。
  void set_base_seed(const core::Ecef& seed) noexcept;
  /// 设置下一次 SPP 迭代使用的流动站 ECEF 初值（米）。
  void set_rover_seed(const core::Ecef& seed) noexcept;

  /// 返回最近一次保留的基站数值种子。
  [[nodiscard]] std::optional<core::Ecef> base_running_seed() const noexcept;
  /// 返回最近一次保留的流动站数值种子。
  [[nodiscard]] std::optional<core::Ecef> rover_running_seed() const noexcept;

  /**
   * 仅对配对历元进行双站独立 SPP、站端几何与共视信号提取，生成 PreparedEpoch 快照。
   * 不执行后续 RTK 估计器。
   */
  PreparedEpoch prepare(const sync::EpochPair& pair);

  /**
   * 对已准备好的 PreparedEpoch 执行下游定位估计（Code DD, Float WLS, Float EKF 等）。
   */
  estimation::Solution solve_prepared(const PreparedEpoch& prepared);

  /**
   * 统一消费 PairOutcome（包含 EpochPair 或 Unpaired），执行准备与解算全流程。
   */
  ProcessOutcome process(const sync::PairOutcome& outcome);
  const nlohmann::json& shadow_diagnostics() const noexcept { return shadow_; }

  /**
   * 重置估计器内部动态滤波与跟踪状态。
   */
  void reset();

 private:
  nlohmann::json shadow_;
  const SolveConfig& config_;
  const navigation::NavigationStore& store_;

  std::optional<core::Ecef> base_running_seed_;
  std::optional<core::Ecef> rover_running_seed_;

  quality::ArcTracker base_tracker_;
  quality::ArcTracker rover_tracker_;
  std::optional<estimation::FloatFilter> float_filter_;
  std::optional<estimation::FloatState> last_float_state_for_audit_;
  std::vector<models::StationSignalRow> last_geometry_rows_for_audit_;
};

}  // namespace rtk::engine
