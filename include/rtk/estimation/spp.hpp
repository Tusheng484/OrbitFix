#pragma once

#include "rtk/decode/observation.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/navigation/store.hpp"

#include <map>
#include <optional>
#include <vector>

namespace rtk::estimation {

/// 单颗候选星的 SPP 审计量。残差只对最终入解行有定义。
struct SppSatelliteAudit {
  navigation::OrbitClass orbit = navigation::OrbitClass::Meo;
  std::string observation_model = "dual_if";
  std::optional<double> broadcast_accuracy_m;
  std::optional<double> code_variance_m2;
  std::optional<double> residual_m;
  std::optional<double> normalized_residual;
};

/**
 * 单历元伪距单点定位（SPP）详细解算结果与快照。
 * 包含最终定位解、收敛终点处的站端几何、各星信号质量评估以及采用/剔除卫星信息。
 */
struct SppDetailedResult {
  Solution solution;
  std::map<core::SatelliteId, models::Geometry> geometries;
  std::map<core::SatelliteId, models::DualSignalQualityAssessment> quality_assessments;
  std::vector<core::SatelliteId> used_satellites;
  std::vector<core::SatelliteId> rejected_satellites;
  std::map<core::SatelliteId, Reason> rejection_reasons;
  std::map<core::SatelliteId, SppSatelliteAudit> satellite_audit;
};

/**
 * 求解 GPS / BDS / GPS+BDS 联合无电离层组合（IF）单历元伪距单点定位（SPP）的详细结果。
 *
 * 状态向量: 单星座 [X, Y, Z, b]^T，联合双星座 [X, Y, Z, b_gps, ISB]^T (以米为单位)。
 * 观测组合: P_IF = alpha * P1 + beta * P2。
 * 几何模型: evaluate_geometry 计算信号发射时刻、Sagnac 自转及视线向量。
 * 对流层: 标准大气 Saastamoinen 延迟模型。
 * 求解器: 迭代高斯-牛顿加权最小二乘 (weighted_ls)，最多 10 次迭代，收敛阈值 1e-4 m。
 * 粗差探测: 白化残差绝对值 > 5.0，至多排除 3 颗卫星并在保持多余观测前提下从数值种子重解。
 * 导出几何: 基于最终收敛位置（或种子位置）以及所选星历计算所有候选卫星的最终站端 Geometry。
 */
SppDetailedResult solve_spp_detailed(
    const decode::MeasurementEpoch& epoch,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const std::optional<core::Ecef>& seed);

/**
 * 求解单历元伪距单点定位（SPP）标准接口（包装 solve_spp_detailed）。
 */
Solution solve_spp(
    const decode::MeasurementEpoch& epoch,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const std::optional<core::Ecef>& seed);

}  // namespace rtk::estimation
