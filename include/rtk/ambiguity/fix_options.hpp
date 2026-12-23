#ifndef RTK_AMBIGUITY_FIX_OPTIONS_HPP_
#define RTK_AMBIGUITY_FIX_OPTIONS_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace rtk::ambiguity {

enum class SubsetMode { Legacy, Shadow };

/** 整周模糊度固定门禁配置选项。
 * 连续锁定时长使用秒，仰角使用度；残差阈值是标准差或无量纲统计量。
 * `allow_partial` 和 `allow_single_constellation` 默认关闭，以保证多组
 * 联合固定时任一必要组失败都会整体拒绝。
 */
struct FixOptions {
  std::string receiver_pair_class;
  std::size_t min_satellites = 6;
  std::size_t min_dd_directions = 5;
  double min_continuous_seconds = 10.0;
  double min_elevation_deg = 15.0;
  double ratio_threshold = 3.0;
  std::uint64_t max_search_nodes = 100000;
  double ratio_s1_epsilon = 1e-12;
  double ratio_s2_diff_epsilon = 1e-8;
  double max_global_residual_chi2_factor = 5.0;  // v^T R^-1 v <= m + factor * sqrt(2m)
  double max_single_residual_sigma = 5.0;         // |v_i| / sqrt(R_ii) 的上限
  double max_position_mahalanobis2 = 25.0;        // 位置增量的 Mahalanobis^2 上限
  bool velocity_gate_enabled = true;               // 是否执行独立的速度一致性门禁
  double max_velocity_mahalanobis2 = 25.0;        // 速度增量的 Mahalanobis^2 上限
  double position_model_floor_m2 = 0.25;          // 未建模位置误差方差底噪 (m^2)
  bool allow_partial = false;                     // 允许高仰角成熟弧子集固定（PAR）
  bool allow_single_constellation = false;        // 允许单星座独立候选回退
  bool joint_direction_gate_enabled = false;     // 联合候选合计方向准入；单星座门限保持原值
  SubsetMode subset_mode = SubsetMode::Legacy;
};

}  // namespace rtk::ambiguity

#endif  // RTK_AMBIGUITY_FIX_OPTIONS_HPP_
