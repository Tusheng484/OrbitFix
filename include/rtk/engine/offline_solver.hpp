#pragma once

#include <filesystem>
#include "rtk/engine/solve_output.hpp"

namespace rtk::engine {

/** 执行离线文件定位求解。
 * 读取配置文件，预加载广播星历并调度基站与流动站观测流，
 * 按配置执行 SPP、码双差、浮点 WLS/EKF 及模糊度固定流程，并将解输出至目标 CSV/JSONL 文件。
 * 输出文件使用暂存后提交策略；成功返回 0，失败输出错误信息并返回非零。
 */
int solve_file(const std::filesystem::path& config_path, const SolveOutputOptions& options = {});

/** 执行双站离线数据准备流程。
 * 读取配置文件与双站观测流（RINEX 或 OEM），进行星历预载、时间配对、
 * 双站独立 SPP、站端几何计算与共视提取，并导出 JSONL 审计流。
 * 不执行后续 RTK 模糊度固定和滤波解算。
 * 准备态导出包含双站观测、共视和拒绝原因；成功返回 0，失败输出错误信息并返回非零。
 */
int prepare_file(const std::filesystem::path& config_path);

}  // namespace rtk::engine
