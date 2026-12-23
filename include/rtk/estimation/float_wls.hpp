#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/estimation/state_layout.hpp"
#include "rtk/models/double_difference.hpp"
#include "rtk/navigation/store.hpp"
#include "rtk/sync/epoch_pairer.hpp"

#include <optional>
#include <string>
#include <vector>

namespace rtk::estimation {

struct FloatWlsResult {
  /** 单历元解；状态不可用时仍可携带失败原因。 */
  Solution solution;
  /** 按 StateLayout 排列的浮点状态向量和协方差。 */
  std::optional<FloatState> state;
  /** 因弧段、参考星或质量门禁排除的双差行。 */
  std::vector<models::DdRowId> excluded;
  /** 实际参与几何构造的观测行快照，供固定验后复算。 */
  std::vector<models::StationSignalRow> geometry_rows;
};

/**
 * 多系统分组双频单历元浮点加权最小二乘求解器 (WLS)。
 *
 * 支持 GPS (L1/L2) 与 BDS (B1I/B3I) 等多星座分组双差联合估计流动站 3D 位置与各组载波相位浮点模糊度。
 * 严格保留双差共享位置参数产生的跨组完整协方差非对角项。
 * 位置状态为 3 维 ECEF（m）；每个目标星、每个双频信号各有一个双差
 * 载波相位模糊度状态（cycles）。启用残余电离层模型时，电离层状态排在
 * 模糊度之后，单位为 m。该函数只生成浮点解，不执行整数固定。
 *
 * @param geometry_rows 预先组织好的基站与流动站双频观测几何行集合
 * @param epoch_time 历元时间
 * @param base_pos 基准站真实坐标
 * @param rover_seed 流动站初始位置
 * @param model_cfg 观测模型配置
 * @param explicit_references 每组指定的参考星映射（若为空或某组缺失，自动选取该组最小仰角最大者）
 * @param base_coord_id 基准站坐标系标识
 * @return FloatWlsResult
 */
FloatWlsResult solve_grouped_float_wls(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const core::Ecef& rover_seed,
    const models::ModelConfig& model_cfg,
    const models::GroupReferences& explicit_references = {},
    const std::string& base_coord_id = "",
    const std::string& residual_atmosphere = "short_residual",
    double iono_prior_sigma_m = 1.0,
    const quality::QualityEpoch* base_q = nullptr,
    const quality::QualityEpoch* rover_q = nullptr,
    const std::string& base_station_name = "base",
    const std::string& rover_station_name = "rover");

/**
 * 多系统分组双频同步历元对 WLS 求解器重载。
 *
 * @param pair 同步基准站与流动站观测历元对
 * @param store 广播星历存储库
 * @param config 解算配置（包含 systems 支持列表）
 * @param rover_seed 流动站初值坐标
 * @param explicit_references 每组指定的参考星映射
 * @param base_q 基站历元质量快照（用于弧段身份继承）
 * @param rover_q 流动站历元质量快照（用于弧段身份继承）
 * @return FloatWlsResult
 */
FloatWlsResult solve_grouped_float_wls(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const core::Ecef& rover_seed,
    const models::GroupReferences& explicit_references = {},
    const quality::QualityEpoch* base_q = nullptr,
    const quality::QualityEpoch* rover_q = nullptr);

/**
 * GPS 双频单历元浮点加权最小二乘求解器 (WLS)。
 *
 * 联合求解流动站 3D 位置与双差载波相位浮点模糊度 (L1/L2)。
 * 严格保留双差共享参考星产生的全协方差非对角项。
 *
 * @param pair 同步基准站与流动站观测历元对
 * @param store 广播星历存储库
 * @param config 解算配置
 * @param rover_seed 流动站初值坐标（通常来自单站 SPP，仅用于非线性几何展开，绝不吸收其协方差）
 * @param explicit_reference 显式指定的参考星（若为空则自动选取两站最小仰角最大者）
 * @param base_q 基站历元质量快照（用于弧段身份继承）
 * @param rover_q 流动站历元质量快照（用于弧段身份继承）
 * @return FloatWlsResult 包含解算结果、完整浮点状态与被排除的观测行
 *
 * 该重载负责从同步历元和广播星历组织几何行，再调用底层分组 WLS；
 * `rover_seed` 仅用于几何线性化，不会把其协方差带入拟合。
 */
FloatWlsResult solve_float_wls(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const core::Ecef& rover_seed,
    std::optional<core::SatelliteId> explicit_reference = std::nullopt,
    const quality::QualityEpoch* base_q = nullptr,
    const quality::QualityEpoch* rover_q = nullptr);

/**
 * 底层/单元测试直接调用的单历元 WLS 求解器重载。
 *
 * @param geometry_rows 预先组织好的基站与流动站双频观测几何行集合
 * @param epoch_time 历元时间
 * @param base_pos 基准站真实坐标
 * @param rover_seed 流动站初始位置
 * @param model_cfg 观测模型配置
 * @param explicit_reference 显式指定的参考星（若为空则自动选取两站最小仰角最大者）
 * @param base_coord_id 基准站坐标系标识
 * @param base_q 基站历元质量快照（用于弧段身份继承）
 * @param rover_q 流动站历元质量快照（用于弧段身份继承）
 * @param base_station_name 基准站名称
 * @param rover_station_name 流动站名称
 * @return FloatWlsResult
 */
FloatWlsResult solve_float_wls(
    const std::vector<models::StationSignalRow>& geometry_rows,
    const core::GnssTime& epoch_time,
    const core::Ecef& base_pos,
    const core::Ecef& rover_seed,
    const models::ModelConfig& model_cfg,
    std::optional<core::SatelliteId> explicit_reference = std::nullopt,
    const std::string& base_coord_id = "",
    const quality::QualityEpoch* base_q = nullptr,
    const quality::QualityEpoch* rover_q = nullptr,
    const std::string& base_station_name = "base",
    const std::string& rover_station_name = "rover");

}  // namespace rtk::estimation
