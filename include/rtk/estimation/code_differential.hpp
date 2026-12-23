#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/navigation/store.hpp"
#include "rtk/sync/epoch_pairer.hpp"

namespace rtk::estimation {

/** 解算双站 GPS/BDS IF 码双差伪距差分定位 (DGNSS)。
 * 严格使用两站公用星历版本、消除接收机与卫星钟差、以“两站较低仰角最大”者
 * 为基准星构建组内完整协方差 R_dd。输出只含当前历元的 ECEF 位置（m），
 * 不保存跨历元状态；`rover_seed` 只用于流动站端几何线性化。
 */
Solution solve_code_differential(
    const sync::EpochPair& pair,
    const navigation::NavigationStore& store,
    const engine::SolveConfig& config,
    const core::Ecef& rover_seed);

}  // namespace rtk::estimation
