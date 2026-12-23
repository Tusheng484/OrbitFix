#ifndef RTK_AMBIGUITY_FIX_VALIDATOR_HPP_
#define RTK_AMBIGUITY_FIX_VALIDATOR_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "rtk/ambiguity/conditional_fix.hpp"
#include "rtk/ambiguity/fix_candidates.hpp"
#include "rtk/ambiguity/fix_options.hpp"
#include "rtk/core/coordinates.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/estimation/state_layout.hpp"
#include "rtk/models/double_difference.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/quality/arc_tracker.hpp"

namespace rtk::ambiguity {
/** 固定求解全流程诊断信息。
 * `eligible` 表示已通过输入和组级准入，`accepted` 还要求整数搜索、
 * Ratio 检验以及固定后残差/位移门禁全部通过；`reason` 是稳定诊断码。
 */
struct FixDiagnostics {
  bool eligible = false;
  bool accepted = false;
  std::string reason;
  std::optional<double> ratio;
  std::optional<double> s1;
  std::optional<double> s2;
  std::size_t dimension = 0;
  std::uint64_t nodes = 0;
  struct Group {
    models::DdGroupKey key;
    std::optional<core::SatelliteId> reference;
    std::size_t satellites = 0;
    std::size_t integer_dimension = 0;
    std::string exclusion_reason;
  };
  std::vector<Group> groups;
  struct Candidate {
    std::string name;
    std::vector<models::DdGroupKey> groups;
    bool accepted = false;
    std::string reason;
    std::optional<double> ratio;
    std::optional<double> s1;
    std::optional<double> s2;
    std::size_t dimension = 0;
    std::uint64_t nodes = 0;
    std::optional<core::Ecef> velocity_delta_m_s;
    std::optional<core::Ecef> velocity_cov_eigenvalues_m2_s2;
    std::optional<double> velocity_cov_condition;
    std::optional<double> velocity_mahalanobis2;
    std::optional<double> fixed_residual_weighted_sse;
    std::optional<std::size_t> fixed_residual_rows;
  };
  std::vector<Candidate> candidates;

  std::vector<CandidateAssessment> shadow;
  std::size_t shadow_reused = 0;  // Matching production assessments, including rejections.
  SelectionResult trace_selection;
  SelectionResult consistent_selection;
  std::optional<core::Ecef> prediction;
  std::optional<Eigen::Matrix3d> startup_prediction_covariance_m2;
  [[nodiscard]] bool is_residual_rejected() const noexcept {
    return reason == "fixed_residual_rejected" ||
           reason == "covariance_not_spd" ||
           reason == "global_chi2_rejected" ||
           reason == "single_residual_rejected" ||
           reason == "mahalanobis_position_rejected" ||
           reason == "mahalanobis_velocity_rejected";
  }
};

/** 一次固定尝试的结果包装。`fixed` 为空表示没有可发布的条件化状态。 */
struct FixAttempt {
  std::optional<ConditionalFix> fixed;
  FixDiagnostics diagnostics;
};

/** 对全部必要且预先声明兼容的双差组执行一次联合整数搜索。
 * 任一必要组不合格即整体拒绝，不进行动态删组、PAR 或 hold；只有显式
 * 开启对应 FixOptions 后才允许单星座回退或成熟弧子集固定。
 */
FixAttempt attempt_grouped_fix(
    const estimation::FloatState& float_state,
    const estimation::Solution& float_solution,
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& rover_quality,
    const quality::QualityEpoch& base_quality,
    const models::ModelConfig& model_cfg,
    const std::vector<models::DdGroupKey>& required_groups,
    const FixOptions& options = {});

/**
 * 执行 GPS 单历元整周模糊度搜索、候选资格检验、Ratio 门禁与验后残差/位移验证。
 *
 * 严格保持输入浮点滤波状态与解只读不变性，不向任何持续滤波器注入固定结果。
 *
 * @param float_state 当前提交的浮点状态（只读）
 * @param float_solution 当前浮点解结果（用于判断 filter_action 与解状态）
 * @param geometry_rows 当前历元预组织的双端几何观测行
 * @param base_pos 已认可的基站 ECEF 坐标
 * @param rover_quality 流动站历元质量与观测弧记录
 * @param base_quality 基准站历元质量与观测弧记录
 * @param model_cfg 观测模型配置（高度角、对流层、码/相方差）
 * @param options 门槛选项
 * @return FixAttempt 结构体
 */
FixAttempt attempt_gps_fix(
    const estimation::FloatState& float_state,
    const estimation::Solution& float_solution,
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::Ecef& base_pos,
    const quality::QualityEpoch& rover_quality,
    const quality::QualityEpoch& base_quality,
    const models::ModelConfig& model_cfg,
    const FixOptions& options = {});

}  // namespace rtk::ambiguity

#endif  // RTK_AMBIGUITY_FIX_VALIDATOR_HPP_
