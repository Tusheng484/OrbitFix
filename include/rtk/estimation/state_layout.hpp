#pragma once

#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"
#include "rtk/core/signal_id.hpp"
#include "rtk/decode/events.hpp"
#include "rtk/decode/observation.hpp"
#include "rtk/models/dd_ionosphere.hpp"
#include "rtk/models/signal_profile.hpp"
#include "rtk/quality/arc_tracker.hpp"
#include "rtk/quality/reference_selector.hpp"

#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

namespace rtk::estimation {

/** 一个双差载波相位模糊度在状态向量中的稳定身份。
 * `target` 和 `reference` 定义卫星差分方向；四个 ArcId 分别记录基站/流动站
 * 两颗卫星使用的观测弧，用于换弧和参考星切换时阻止错误继承。`bias_class`
 * 区分硬件/信号偏差模型，`group` 在多星座分组模式下提供显式组身份。
 */
struct AmbiguityKey {
  core::SignalId signal;
  core::SatelliteId target;
  core::SatelliteId reference;
  decode::ArcId target_base;
  decode::ArcId target_rover;
  decode::ArcId reference_base;
  decode::ArcId reference_rover;
  std::string bias_class = "gps_1c";  // 偏差类标识
  std::optional<models::DdGroupKey> group = std::nullopt;

  AmbiguityKey(core::SignalId sig, core::SatelliteId tgt, core::SatelliteId ref,
               decode::ArcId tb, decode::ArcId tr, decode::ArcId rb, decode::ArcId rr,
               std::string bc = "gps_1c",
               std::optional<models::DdGroupKey> grp = std::nullopt)
      : signal(sig), target(tgt), reference(ref),
        target_base(std::move(tb)), target_rover(std::move(tr)),
        reference_base(std::move(rb)), reference_rover(std::move(rr)),
        bias_class(std::move(bc)), group(std::move(grp)) {}

  bool operator==(const AmbiguityKey& o) const noexcept {
    if (signal != o.signal || target != o.target || reference != o.reference ||
        target_base != o.target_base || target_rover != o.target_rover ||
        reference_base != o.reference_base || reference_rover != o.reference_rover ||
        bias_class != o.bias_class) {
      return false;
    }
    if (group.has_value() && o.group.has_value()) {
      return *group == *o.group;
    }
    return true;
  }
  bool operator!=(const AmbiguityKey& o) const noexcept {
    return !(*this == o);
  }
  bool operator<(const AmbiguityKey& o) const noexcept {
    if (signal != o.signal) return signal < o.signal;
    if (target != o.target) return target < o.target;
    if (reference != o.reference) return reference < o.reference;
    if (bias_class != o.bias_class) return bias_class < o.bias_class;
    if (target_base != o.target_base) return target_base < o.target_base;
    if (target_rover != o.target_rover) return target_rover < o.target_rover;
    if (reference_base != o.reference_base) return reference_base < o.reference_base;
    if (reference_rover != o.reference_rover) return reference_rover < o.reference_rover;
    if (group.has_value() && o.group.has_value()) {
      return *group < *o.group;
    }
    return false;
  }
};

/** 浮点状态的列布局及双差组元数据。
 * 状态排列固定为：运动状态（静态为 3 维位置，动态为 3 维位置加 3 维速度）、
 * 载波模糊度、残余电离层。
 * `ambiguities` 的顺序由调用方确定性排序；所有列索引辅助函数都以该顺序
 * 返回全状态列号，找不到对象时返回 -1。
 */
struct StateLayout {
  bool kinematic = false;
  std::vector<models::DdGroupKey> groups;         // 显式双差分组元数据
  std::vector<AmbiguityKey> ambiguities;          // 排列稳定，由确定性排序决定
  std::vector<models::IonosphereKey> ionospheres; // 显式双差残余电离层参数

  int num_pos_states() const noexcept {
    return kinematic ? 6 : 3;
  }

  int num_ambiguities() const noexcept {
    return static_cast<int>(ambiguities.size());
  }

  int num_ionospheres() const noexcept {
    return static_cast<int>(ionospheres.size());
  }

  int size() const noexcept {
    return num_pos_states() + num_ambiguities() + num_ionospheres();
  }

  int ambiguity_column(const AmbiguityKey& key) const noexcept {
    for (std::size_t i = 0; i < ambiguities.size(); ++i) {
      if (ambiguities[i] == key) {
        return num_pos_states() + static_cast<int>(i);
      }
    }
    return -1;
  }

  int ambiguity_column(
      const core::SatelliteId& target,
      const core::SatelliteId& reference,
      const core::SignalId& signal,
      const std::optional<models::DdGroupKey>& grp = std::nullopt) const noexcept {
    for (std::size_t i = 0; i < ambiguities.size(); ++i) {
      const auto& amb = ambiguities[i];
      if (amb.target == target && amb.reference == reference && amb.signal == signal) {
        if (grp.has_value() && amb.group.has_value() && *amb.group != *grp) {
          continue;
        }
        return num_pos_states() + static_cast<int>(i);
      }
    }
    return -1;
  }

  int ionosphere_column(const models::IonosphereKey& key) const noexcept {
    const int base = num_pos_states() + num_ambiguities();
    for (std::size_t i = 0; i < ionospheres.size(); ++i) {
      if (ionospheres[i] == key) {
        return base + static_cast<int>(i);
      }
    }
    return -1;
  }

  int ionosphere_column(
      const core::SatelliteId& target,
      const core::SatelliteId& reference,
      const std::optional<models::DdGroupKey>& grp = std::nullopt) const noexcept {
    const int base = num_pos_states() + num_ambiguities();
    for (std::size_t i = 0; i < ionospheres.size(); ++i) {
      const auto& iono = ionospheres[i];
      if (iono.target == target && iono.reference == reference) {
        if (grp.has_value() && iono.group != *grp) {
          continue;
        }
        return base + static_cast<int>(i);
      }
    }
    return -1;
  }

  std::vector<int> ambiguity_columns() const {
    std::vector<int> cols;
    cols.reserve(ambiguities.size());
    const int pos = num_pos_states();
    for (int i = 0; i < num_ambiguities(); ++i) {
      cols.push_back(pos + i);
    }
    return cols;
  }

  std::vector<int> noninteger_columns() const {
    std::vector<int> cols;
    const int pos = num_pos_states();
    const int n_iono = num_ionospheres();
    cols.reserve(static_cast<std::size_t>(pos + n_iono));
    for (int i = 0; i < pos; ++i) {
      cols.push_back(i);
    }
    const int base = pos + num_ambiguities();
    for (int i = 0; i < n_iono; ++i) {
      cols.push_back(base + i);
    }
    return cols;
  }

  bool has_ambiguity(const AmbiguityKey& key) const noexcept {
    return ambiguity_column(key) >= 0;
  }

  std::optional<int> find_ambiguity_index(const AmbiguityKey& key) const noexcept {
    for (std::size_t i = 0; i < ambiguities.size(); ++i) {
      if (ambiguities[i] == key) {
        return static_cast<int>(i);
      }
    }
    return std::nullopt;
  }

  bool contains_target(const core::SatelliteId& sat, const core::SignalId& sig) const noexcept {
    for (const auto& amb : ambiguities) {
      if (amb.target == sat && amb.signal == sig) {
        return true;
      }
    }
    return false;
  }

  std::vector<AmbiguityKey> group_ambiguities(const models::DdGroupKey& grp) const {
    std::vector<AmbiguityKey> res;
    for (const auto& amb : ambiguities) {
      if (amb.group.has_value()) {
        if (*amb.group == grp) res.push_back(amb);
      } else if (amb.signal.constellation() == grp.constellation &&
                 (amb.signal == grp.first || amb.signal == grp.second)) {
        res.push_back(amb);
      }
    }
    return res;
  }

  std::vector<int> group_ambiguity_columns(const models::DdGroupKey& grp) const {
    std::vector<int> cols;
    const int pos = num_pos_states();
    for (std::size_t i = 0; i < ambiguities.size(); ++i) {
      const auto& amb = ambiguities[i];
      if (amb.group.has_value()) {
        if (*amb.group == grp) cols.push_back(pos + static_cast<int>(i));
      } else if (amb.signal.constellation() == grp.constellation &&
                 (amb.signal == grp.first || amb.signal == grp.second)) {
        cols.push_back(pos + static_cast<int>(i));
      }
    }
    return cols;
  }

  bool operator==(const StateLayout& o) const noexcept {
    return kinematic == o.kinematic && groups == o.groups &&
           ambiguities == o.ambiguities && ionospheres == o.ionospheres;
  }

  bool operator!=(const StateLayout& o) const noexcept {
    return !(*this == o);
  }
};

/** 带时间戳的浮点状态快照。
 * `x` 长度必须等于 `layout.size()`，`covariance` 为同顺序的方阵；位置和
 * 速度单位分别为 m、m/s，载波模糊度通常为 cycles，电离层状态为 m。
 */
struct FloatState {
  core::GnssTime time;
  StateLayout layout;
  Eigen::VectorXd x;
  Eigen::MatrixXd covariance;
};

/** 浮点滤波器时间预测参数。
 * `process_noise_accel` 是连续白加速度功率谱密度 q_a（m^2/s^3）；
 * `ionosphere_rw_m2_per_s` 是残余电离层随机游走强度 q_I（m^2/s）；
 * `reset_gap_s` 和 `sample_interval_s` 的单位均为秒。
 */
struct PredictionConfig {
  double process_noise_accel = 1.0;  // q_a = 1.0 m^2/s^3 (连续白加速度功率谱密度)
  double position_process_noise_m2_per_s = 0.0; // q_pos，按 dt 增加位置方差 (m^2/s)
  double ambiguity_process_noise_cycles2_per_s = 0.0; // q_N，按 dt 增加模糊度方差 (cycle^2/s)
  double reset_gap_s = 5.0;          // 最大允许连续预测时间间隔 (秒)，默认 5s；30s 采样设 60s
  double sample_interval_s = 1.0;    // 标称数据采样间隔 (秒)
  double ionosphere_rw_m2_per_s = 1e-4; // q_I = 1e-4 m^2/s (残余电离层随机游走过程噪声)
};

/**
 * 校验状态预测配置。
 * 要求 sample_interval_s > 0, 各过程噪声 >= 0，
 * 且 reset_gap_s >= 1.5 * sample_interval_s（防止在长间隔采样中每历元误重置）。
 * 不满足时抛出 std::invalid_argument。
 */
void validate_prediction_config(const PredictionConfig& config);

/**
 * 从 FloatState 中移除指定的模糊度（例如已失锁或被剔除的卫星观测弧），
 * 提取主子矩阵保留剩余状态与位置/速度之间的完整协方差与交叉相关性，绝不重新重设为对角阵。
 *
 * @param state 原始浮点状态
 * @param keys_to_remove 待移除的 AmbiguityKey 列表
 * @return 移除后的新 FloatState 对象
 */
FloatState remove_ambiguities(
    const FloatState& state,
    const std::vector<AmbiguityKey>& keys_to_remove);

/**
 * 从 FloatState 中仅保留指定的模糊度列表，提取主子矩阵。
 */
FloatState retain_ambiguities(
    const FloatState& state,
    const std::vector<AmbiguityKey>& keys_to_retain);

/**
 * 当基准星发生变更时，根据代数差分关系对状态向量与协方差矩阵执行严格线性变换：
 *   a_s^k = a_s^q - a_k^q
 *   a_q^k = -a_k^q
 * 构造全维变换矩阵 T，执行 x' = T x, P' = T P T^T。
 * 位置/速度状态以及位置协方差保持不变。
 *
 * @param state 当前浮点状态
 * @param decision 参考星选择决策
 * @return 变换成功返回新 FloatState；若无需变换（Keep）返回原状态副本；
 *         若决策为 ResetGroup，或新参考星未在旧状态中，返回 std::nullopt（必须重置模糊度组）。
 */
std::optional<FloatState> transform_reference(
    const FloatState& state,
    const quality::ReferenceDecision& decision);

/**
 * 带有双站观测弧连续性与质量检验的参考星线性变换重载：
 * 额外核查新旧参考星在基准站与流动站的双频 4 条观测弧是否均处于有效 Tracking 状态且未检出周跳/失锁。
 * 若任一观测弧失效，返回 std::nullopt 触发重置，禁止使用已失效参数强行维持固定率。
 */
std::optional<FloatState> transform_reference(
    const FloatState& state,
    const quality::ReferenceDecision& decision,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality);

/**
 * 仅变换指定双差组的参考星。未受影响的运动状态与其它组状态行在 T 中保持单位块，
 * 协方差始终按完整的 T P T^T 投影，因此保留跨组相关。
 * ResetGroup 仅移除指定组的模糊度，不清空其它组或运动状态。
 */
std::optional<FloatState> transform_group_reference(
    const FloatState& state,
    const models::DdGroupKey& group,
    const quality::ReferenceDecision& decision);

/** 带双站观测弧连续性核验的分组参考变换。 */
std::optional<FloatState> transform_group_reference(
    const FloatState& state,
    const models::DdGroupKey& group,
    const quality::ReferenceDecision& decision,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality);

/**
 * 状态先验时间预测：
 * - 静态模式：F = I；可选 q_pos*dt 加到位置方差、q_N*dt 加到各模糊度方差；默认两者均为 0；
 * - 动态模式：常速度模型 F，连续白加速度 q_a 导出的解析 Q 矩阵：
 *     Q_pp = (q_a * dt^3 / 3) * I_3
 *     Q_pv = (q_a * dt^2 / 2) * I_3
 *     Q_vv = (q_a * dt) * I_3
 *     另可选叠加 q_pos*dt 到位置方差、q_N*dt 到各模糊度方差；
 *     P' = F * P * F^T + Q
 *   其中 q_a 单位 m^2/s^3，q_pos 单位 m^2/s，q_N 单位 cycle^2/s。
 * - 安全门禁：
 *     若 dt <= 0（旧时刻或非增），抛出 std::invalid_argument（旧时刻拒绝）；
 *     若 dt > config.reset_gap_s，返回 std::nullopt（长间隔失锁重置）。
 *
 * @param state 当前浮点状态
 * @param next_time 预测目标时刻
 * @param config 预测配置
 * @return 预测成功返回新候选 FloatState；若间隔超限需重置返回 std::nullopt。
 */
std::optional<FloatState> predict(
    const FloatState& state,
    const core::GnssTime& next_time,
    const PredictionConfig& config);

}  // namespace rtk::estimation
