#include "rtk/estimation/state_layout.hpp"

#include "rtk/core/time_system.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace rtk::estimation {

void validate_prediction_config(const PredictionConfig& config) {
  // 预测配置决定 F/Q 的时间尺度；先检查有限性和单位约束，避免无效参数
  // 在后续矩阵运算中传播成 NaN 或负方差。
  if (!std::isfinite(config.sample_interval_s) || config.sample_interval_s <= 0.0) {
    throw std::invalid_argument("PredictionConfig: sample_interval_s must be a positive finite number");
  }
  if (!std::isfinite(config.process_noise_accel) || config.process_noise_accel < 0.0) {
    throw std::invalid_argument("PredictionConfig: process_noise_accel must be non-negative and finite");
  }
  if (!std::isfinite(config.position_process_noise_m2_per_s) ||
      config.position_process_noise_m2_per_s < 0.0) {
    throw std::invalid_argument(
        "PredictionConfig: position_process_noise_m2_per_s must be non-negative and finite");
  }
  if (!std::isfinite(config.ambiguity_process_noise_cycles2_per_s) ||
      config.ambiguity_process_noise_cycles2_per_s < 0.0) {
    throw std::invalid_argument(
        "PredictionConfig: ambiguity_process_noise_cycles2_per_s must be non-negative and finite");
  }
  if (!std::isfinite(config.ionosphere_rw_m2_per_s) || config.ionosphere_rw_m2_per_s < 0.0) {
    throw std::invalid_argument("PredictionConfig: ionosphere_rw_m2_per_s must be non-negative and finite");
  }
  if (!std::isfinite(config.reset_gap_s) || config.reset_gap_s <= 0.0) {
    throw std::invalid_argument("PredictionConfig: reset_gap_s must be a positive finite number");
  }
  if (config.reset_gap_s < 1.5 * config.sample_interval_s) {
    throw std::invalid_argument(
        "PredictionConfig: reset_gap_s (" + std::to_string(config.reset_gap_s) +
        "s) must be >= 1.5 * sample_interval_s (" +
        std::to_string(1.5 * config.sample_interval_s) + "s)");
  }
}

FloatState remove_ambiguities(
    const FloatState& state,
    const std::vector<AmbiguityKey>& keys_to_remove) {
  // 先按完整 AmbiguityKey 匹配待删项，再交给 retain_ambiguities 统一重排
  // 状态和协方差；这样删除不会破坏位置/模糊度/电离层的列对应关系。
  if (keys_to_remove.empty()) {
    return state;
  }

  std::vector<AmbiguityKey> keys_to_retain;
  keys_to_retain.reserve(state.layout.ambiguities.size());

  for (const auto& key : state.layout.ambiguities) {
    const bool should_remove = std::any_of(
        keys_to_remove.begin(), keys_to_remove.end(),
        [&key](const AmbiguityKey& k) { return k == key; });
    if (!should_remove) {
      keys_to_retain.push_back(key);
    }
  }

  return retain_ambiguities(state, keys_to_retain);
}

FloatState retain_ambiguities(
    const FloatState& state,
    const std::vector<AmbiguityKey>& keys_to_retain) {
  // 位置/速度列始终保留；电离层列只有在对应目标-参考对仍有模糊度时保留，
  // 避免孤立电离层参数继续参与预测和更新。
  const int num_pos = state.layout.num_pos_states();
  const int old_num_amb = state.layout.num_ambiguities();

  std::vector<int> keep_indices;
  keep_indices.reserve(static_cast<std::size_t>(num_pos) + keys_to_retain.size() + state.layout.ionospheres.size());
  for (int i = 0; i < num_pos; ++i) {
    keep_indices.push_back(i);
  }

  std::vector<AmbiguityKey> kept_keys;
  kept_keys.reserve(keys_to_retain.size());

  for (std::size_t i = 0; i < state.layout.ambiguities.size(); ++i) {
    const auto& key = state.layout.ambiguities[i];
    const bool should_keep = std::any_of(
        keys_to_retain.begin(), keys_to_retain.end(),
        [&key](const AmbiguityKey& k) { return k == key; });
    if (should_keep) {
      kept_keys.push_back(key);
      keep_indices.push_back(num_pos + static_cast<int>(i));
    }
  }

  std::vector<models::IonosphereKey> kept_ionos;
  const int iono_base = num_pos + old_num_amb;
  for (std::size_t i = 0; i < state.layout.ionospheres.size(); ++i) {
    const auto& iono = state.layout.ionospheres[i];
    const bool target_active = std::any_of(
        kept_keys.begin(), kept_keys.end(),
        [&iono](const AmbiguityKey& amb) {
          if (amb.group.has_value() && *amb.group != iono.group) return false;
          return amb.target == iono.target && amb.reference == iono.reference;
        });
    if (target_active) {
      kept_ionos.push_back(iono);
      keep_indices.push_back(iono_base + static_cast<int>(i));
    }
  }

  if (kept_keys.size() == state.layout.ambiguities.size() &&
      kept_ionos.size() == state.layout.ionospheres.size()) {
    return state;
  }

  const int new_size = static_cast<int>(keep_indices.size());
  Eigen::VectorXd new_x(new_size);
  Eigen::MatrixXd new_P(new_size, new_size);

  for (int j = 0; j < new_size; ++j) {
    const int idx_j = keep_indices[j];
    new_x(j) = state.x(idx_j);
    for (int k = 0; k < new_size; ++k) {
      const int idx_k = keep_indices[k];
      new_P(j, k) = state.covariance(idx_j, idx_k);
    }
  }

  StateLayout new_layout;
  new_layout.kinematic = state.layout.kinematic;
  new_layout.groups = state.layout.groups;
  new_layout.ambiguities = std::move(kept_keys);
  new_layout.ionospheres = std::move(kept_ionos);

  return FloatState{state.time, new_layout, new_x, new_P};
}

std::optional<FloatState> transform_reference(
    const FloatState& state,
    const quality::ReferenceDecision& decision) {
  // 参考星切换是状态空间的线性换基，不是重新估计：先验证旧参考和新参考
  // 的每个信号/偏差类都有成对状态，再以全维 T 同时变换 x 与 P。
  if (decision.action == quality::ReferenceAction::Keep) {
    return state;
  }
  if (decision.action == quality::ReferenceAction::ResetGroup) {
    return std::nullopt;
  }

  if (!decision.current.has_value() || !decision.previous.has_value()) {
    return std::nullopt;
  }

  const core::SatelliteId k = *decision.current;
  const core::SatelliteId q = *decision.previous;

  if (k == q) {
    return state;
  }

  // 1. 提取所有频点/偏差类型分组，并确认新参考星 k 在每个分组中均存在旧状态
  std::vector<AmbiguityKey> k_keys;
  for (const auto& amb : state.layout.ambiguities) {
    if (amb.reference != q) {
      return std::nullopt;  // 旧状态参考星必须与 decision.previous 一致
    }
    if (amb.target == k) {
      k_keys.push_back(amb);
    }
  }

  if (k_keys.empty()) {
    return std::nullopt;  // 新参考星 k 未在旧状态中，无法代数线性变换
  }

  // 核查每一个旧模糊度的 (signal, bias_class) 都能找到对应的 k_key
  auto find_k_key = [&k_keys](const core::SignalId& sig, const std::string& bias)
      -> const AmbiguityKey* {
    for (const auto& kk : k_keys) {
      if (kk.signal == sig && kk.bias_class == bias) {
        return &kk;
      }
    }
    return nullptr;
  };

  for (const auto& amb : state.layout.ambiguities) {
    if (!find_k_key(amb.signal, amb.bias_class)) {
      return std::nullopt;  // 某频点缺少 k 的旧模糊度
    }
  }

  // 2. 生成新状态的 AmbiguityKey 列表
  std::vector<AmbiguityKey> new_ambiguities;
  new_ambiguities.reserve(state.layout.ambiguities.size());

  for (const auto& old_amb : state.layout.ambiguities) {
    const AmbiguityKey* k_key = find_k_key(old_amb.signal, old_amb.bias_class);
    if (!k_key) {
      return std::nullopt;
    }

    if (old_amb.target == k) {
      // 旧目标为 k，新参考为 k，则旧参考 q 转为以 k 为参考的目标星
      // a_q^k = -a_k^q
      new_ambiguities.push_back(AmbiguityKey{
          old_amb.signal,
          q,
          k,
          k_key->reference_base,
          k_key->reference_rover,
          k_key->target_base,
          k_key->target_rover,
          old_amb.bias_class,
          old_amb.group});
    } else {
      // 普通目标星 s (s != k 且 s != q)
      // a_s^k = a_s^q - a_k^q
      new_ambiguities.push_back(AmbiguityKey{
          old_amb.signal,
          old_amb.target,
          k,
          old_amb.target_base,
          old_amb.target_rover,
          k_key->target_base,
          k_key->target_rover,
          old_amb.bias_class,
          old_amb.group});
    }
  }

  // 3. 对新模糊度键进行确定性排序
  std::sort(new_ambiguities.begin(), new_ambiguities.end());

  StateLayout new_layout;
  new_layout.kinematic = state.layout.kinematic;
  new_layout.groups = state.layout.groups;
  new_layout.ambiguities = new_ambiguities;

  // 4. 构造全维变换矩阵 T (N x N)
  const int N = state.layout.size();
  const int num_pos = state.layout.num_pos_states();
  Eigen::MatrixXd T = Eigen::MatrixXd::Zero(N, N);

  // 位置/速度部分为单位阵恒等映射
  for (int i = 0; i < num_pos; ++i) {
    T(i, i) = 1.0;
  }

  // 模糊度部分代数投影:
  // 若 new_key.target == q: row = -col(k_key)
  // 若 new_key.target == s: row = col(old_amb_s) - col(k_key)
  for (std::size_t j = 0; j < new_ambiguities.size(); ++j) {
    const auto& new_key = new_ambiguities[j];
    const int new_row = num_pos + static_cast<int>(j);

    const AmbiguityKey* k_key = find_k_key(new_key.signal, new_key.bias_class);
    const int col_k = state.layout.ambiguity_column(*k_key);

    if (new_key.target == q) {
      T(new_row, col_k) = -1.0;
    } else {
      // 查找旧目标 s 的列
      int col_s = -1;
      for (std::size_t c = 0; c < state.layout.ambiguities.size(); ++c) {
        const auto& a = state.layout.ambiguities[c];
        if (a.target == new_key.target && a.signal == new_key.signal &&
            a.bias_class == new_key.bias_class) {
          col_s = num_pos + static_cast<int>(c);
          break;
        }
      }
      if (col_s < 0) {
        return std::nullopt;
      }
      T(new_row, col_s) = 1.0;
      T(new_row, col_k) = -1.0;
    }
  }

  // 5. 投影状态向量与协方差矩阵
  const Eigen::VectorXd new_x = T * state.x;
  Eigen::MatrixXd new_P = T * state.covariance * T.transpose();
  new_P = 0.5 * (new_P + new_P.transpose());  // 对称化数值保护

  return FloatState{state.time, new_layout, new_x, new_P};
}

std::optional<FloatState> transform_reference(
    const FloatState& state,
    const quality::ReferenceDecision& decision,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality) {
  // 带质量快照的重载在换基前额外核对四条观测弧（两站×两颗星）和 ArcId；
  // 任何周跳、失锁或弧身份变化都会返回空值，由上层重置该状态组。
  if (decision.action == quality::ReferenceAction::Keep) {
    return state;
  }
  if (decision.action == quality::ReferenceAction::ResetGroup) {
    return std::nullopt;
  }

  if (!decision.current.has_value() || !decision.previous.has_value()) {
    return std::nullopt;
  }

  const core::SatelliteId k = *decision.current;
  const core::SatelliteId q = *decision.previous;

  if (k == q) {
    return state;
  }

  // 辅助函数：核查指定卫星在质量评估中是否处于有效连续追踪状态且无周跳/失锁
  auto check_arc_continuous = [](const quality::QualityEpoch& epoch,
                                 const core::SatelliteId& sat,
                                 const core::SignalId& sig,
                                 const decode::ArcId& expected_arc) -> bool {
    const auto* rec = epoch.find(sat, sig);
    if (!rec) {
      return false;
    }
    if ((rec->status != quality::ArcStatus::Continuous && rec->status != quality::ArcStatus::NewArc) || !rec->is_valid) {
      return false;
    }
    if (!rec->arc_id.has_value() || *rec->arc_id != expected_arc) {
      return false;
    }
    return true;
  };

  // 检查旧状态中涉及 k 与 q 的所有 4 条观测弧（基站与流动站）是否均保持连续
  for (const auto& amb : state.layout.ambiguities) {
    if (amb.target == k) {
      if (!check_arc_continuous(base_quality, k, amb.signal, amb.target_base) ||
          !check_arc_continuous(rover_quality, k, amb.signal, amb.target_rover) ||
          !check_arc_continuous(base_quality, q, amb.signal, amb.reference_base) ||
          !check_arc_continuous(rover_quality, q, amb.signal, amb.reference_rover)) {
        return std::nullopt;  // 存在周跳、失锁或换弧，必须重置
      }
    }
  }

  return transform_reference(state, decision);
}

std::optional<FloatState> transform_group_reference(
    const FloatState& state,
    const models::DdGroupKey& group,
    const quality::ReferenceDecision& decision) {
  // 分组换基只修改指定 DdGroupKey 的模糊度/电离层行，其余组和运动状态
  // 在 T 中保持单位块；完整 T*P*T^T 会保留跨组交叉协方差。
  if (decision.action == quality::ReferenceAction::Keep) return state;

  auto belongs_to_group = [&group](const AmbiguityKey& ambiguity) {
    if (ambiguity.group.has_value()) return *ambiguity.group == group;
    return ambiguity.signal.constellation() == group.constellation &&
           (ambiguity.signal == group.first || ambiguity.signal == group.second);
  };

  if (decision.action == quality::ReferenceAction::ResetGroup) {
    std::vector<AmbiguityKey> remove;
    for (const auto& ambiguity : state.layout.ambiguities) {
      if (belongs_to_group(ambiguity)) remove.push_back(ambiguity);
    }
    FloatState reduced = remove_ambiguities(state, remove);
    reduced.layout.groups.erase(
        std::remove(reduced.layout.groups.begin(), reduced.layout.groups.end(), group),
        reduced.layout.groups.end());
    return reduced;
  }

  if (!decision.current.has_value() || !decision.previous.has_value()) return std::nullopt;
  const auto current = *decision.current;
  const auto previous = *decision.previous;
  if (current.constellation() != group.constellation ||
      previous.constellation() != group.constellation) {
    return std::nullopt;
  }
  if (current == previous) return state;

  std::map<core::SignalId, std::size_t> current_columns;
  for (std::size_t i = 0; i < state.layout.ambiguities.size(); ++i) {
    const auto& ambiguity = state.layout.ambiguities[i];
    if (!belongs_to_group(ambiguity)) continue;
    if (ambiguity.reference != previous) return std::nullopt;
    if (ambiguity.target == current) current_columns.emplace(ambiguity.signal, i);
  }
  if (current_columns.find(group.first) == current_columns.end() ||
      current_columns.find(group.second) == current_columns.end()) {
    return std::nullopt;
  }

  int current_iono_idx = -1;
  for (std::size_t i = 0; i < state.layout.ionospheres.size(); ++i) {
    const auto& iono = state.layout.ionospheres[i];
    if (iono.group != group) continue;
    if (iono.reference != previous) return std::nullopt;
    if (iono.target == current) {
      current_iono_idx = static_cast<int>(i);
      break;
    }
  }

  FloatState transformed = state;
  const int offset = state.layout.num_pos_states();
  const int dimension = state.layout.size();
  Eigen::MatrixXd transform = Eigen::MatrixXd::Identity(dimension, dimension);

  // 1. 变换模糊度块
  for (std::size_t i = 0; i < state.layout.ambiguities.size(); ++i) {
    const auto& old_ambiguity = state.layout.ambiguities[i];
    if (!belongs_to_group(old_ambiguity)) continue;
    const auto column_it = current_columns.find(old_ambiguity.signal);
    if (column_it == current_columns.end()) return std::nullopt;
    const int row = offset + static_cast<int>(i);
    const int current_column = offset + static_cast<int>(column_it->second);
    transform.row(row).setZero();

    auto new_ambiguity = old_ambiguity;
    if (old_ambiguity.target == current) {
      transform(row, current_column) = -1.0;
      new_ambiguity.target = previous;
      new_ambiguity.reference = current;
      new_ambiguity.target_base = old_ambiguity.reference_base;
      new_ambiguity.target_rover = old_ambiguity.reference_rover;
      new_ambiguity.reference_base = old_ambiguity.target_base;
      new_ambiguity.reference_rover = old_ambiguity.target_rover;
    } else {
      transform(row, row) = 1.0;
      transform(row, current_column) = -1.0;
      const auto& current_key = state.layout.ambiguities[column_it->second];
      new_ambiguity.reference = current;
      new_ambiguity.reference_base = current_key.target_base;
      new_ambiguity.reference_rover = current_key.target_rover;
    }
    transformed.layout.ambiguities[i] = std::move(new_ambiguity);
  }

  // 2. 变换双差电离层块: I_s^k = I_s^q - I_k^q, I_q^k = -I_k^q
  if (current_iono_idx >= 0) {
    const int iono_offset = offset + static_cast<int>(state.layout.ambiguities.size());
    const int current_iono_col = iono_offset + current_iono_idx;
    for (std::size_t i = 0; i < state.layout.ionospheres.size(); ++i) {
      const auto& old_iono = state.layout.ionospheres[i];
      if (old_iono.group != group) continue;
      const int row = iono_offset + static_cast<int>(i);
      transform.row(row).setZero();

      auto new_iono = old_iono;
      if (old_iono.target == current) {
        transform(row, current_iono_col) = -1.0;
        new_iono.target = previous;
        new_iono.reference = current;
      } else {
        transform(row, row) = 1.0;
        transform(row, current_iono_col) = -1.0;
        new_iono.reference = current;
      }
      transformed.layout.ionospheres[i] = new_iono;
    }
  }

  transformed.x = transform * state.x;
  transformed.covariance = transform * state.covariance * transform.transpose();
  transformed.covariance = 0.5 * (transformed.covariance + transformed.covariance.transpose());
  return transformed;
}

std::optional<FloatState> transform_group_reference(
    const FloatState& state,
    const models::DdGroupKey& group,
    const quality::ReferenceDecision& decision,
    const quality::QualityEpoch& base_quality,
    const quality::QualityEpoch& rover_quality) {
  // 分组质量重载只负责弧连续性门禁，实际换基复用上面的代数变换实现。
  if (decision.action != quality::ReferenceAction::Change) {
    return transform_group_reference(state, group, decision);
  }
  if (!decision.current.has_value() || !decision.previous.has_value()) return std::nullopt;

  auto continuous = [](const quality::QualityEpoch& epoch,
                       core::SatelliteId satellite,
                       core::SignalId signal,
                       const decode::ArcId& expected) {
    const auto* record = epoch.find(satellite, signal);
    return record != nullptr && record->is_valid &&
           (record->status == quality::ArcStatus::Continuous || record->status == quality::ArcStatus::NewArc) &&
           record->arc_id.has_value() &&
           *record->arc_id == expected;
  };

  for (const auto& ambiguity : state.layout.ambiguities) {
    const bool in_group = ambiguity.group.has_value()
                              ? *ambiguity.group == group
                              : (ambiguity.signal.constellation() == group.constellation &&
                                 (ambiguity.signal == group.first || ambiguity.signal == group.second));
    if (!in_group || ambiguity.target != *decision.current) continue;
    if (!continuous(base_quality, ambiguity.target, ambiguity.signal, ambiguity.target_base) ||
        !continuous(rover_quality, ambiguity.target, ambiguity.signal, ambiguity.target_rover) ||
        !continuous(base_quality, ambiguity.reference, ambiguity.signal, ambiguity.reference_base) ||
        !continuous(rover_quality, ambiguity.reference, ambiguity.signal, ambiguity.reference_rover)) {
      return std::nullopt;
    }
  }
  return transform_group_reference(state, group, decision);
}

std::optional<FloatState> predict(
    const FloatState& state,
    const core::GnssTime& next_time,
    const PredictionConfig& config) {
  // dt 由 GNSS 时标计算，要求严格递增。短间隔执行先验预测，超出 reset
  // 门限返回空值让滤波器重建状态；所有模糊度保持常值，电离层按随机游走增方差。
  validate_prediction_config(config);

  const double dt = core::seconds_between(next_time, state.time);
  if (dt <= 0.0) {
    throw std::invalid_argument(
        "predict: next_time must be strictly greater than state.time (dt = " +
        std::to_string(dt) + " s <= 0)");
  }

  if (dt > config.reset_gap_s) {
    return std::nullopt;  // 长间隔中断，触发重置
  }

  const int num_iono = state.layout.num_ionospheres();
  const int iono_base = state.layout.num_pos_states() + state.layout.num_ambiguities();

  if (!state.layout.kinematic) {
    // 静态模式：F = I；位置和模糊度随机游走可选，默认均为零。
    FloatState next_state = state;
    next_state.time = next_time;
    const double q_position = config.position_process_noise_m2_per_s * dt;
    for (int i = 0; i < 3; ++i) next_state.covariance(i, i) += q_position;
    const double q_ambiguity = config.ambiguity_process_noise_cycles2_per_s * dt;
    if (q_ambiguity > 0.0) {
      for (int i = 0; i < state.layout.num_ambiguities(); ++i) {
        next_state.covariance(state.layout.num_pos_states() + i,
                              state.layout.num_pos_states() + i) += q_ambiguity;
      }
    }
    if (num_iono > 0 && config.ionosphere_rw_m2_per_s > 0.0) {
      const double q_iono = config.ionosphere_rw_m2_per_s * dt;
      for (int i = 0; i < num_iono; ++i) {
        next_state.covariance(iono_base + i, iono_base + i) += q_iono;
      }
    }
    return next_state;
  }

  // 动态模式：常速度模型与解析白加速度过程噪声 Q
  const int N = state.layout.size();
  Eigen::VectorXd next_x = state.x;
  // 位置增量: p' = p + v * dt
  next_x.segment<3>(0) += dt * state.x.segment<3>(3);

  // 状态转移矩阵 F (只有 F_pv 部分有位置-速度关联)
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(N, N);
  for (int i = 0; i < 3; ++i) {
    F(i, 3 + i) = dt;
  }

  // 解析过程噪声 Q (连续白加速度 q_a 积分)
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(N, N);
  const double qa = config.process_noise_accel;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double q_pp = qa * dt3 / 3.0;
  const double q_pv = qa * dt2 / 2.0;
  const double q_vv = qa * dt;

  for (int i = 0; i < 3; ++i) {
    Q(i, i) = q_pp;
    Q(i, 3 + i) = q_pv;
    Q(3 + i, i) = q_pv;
    Q(3 + i, 3 + i) = q_vv;
  }

  const double q_position = config.position_process_noise_m2_per_s * dt;
  for (int i = 0; i < 3; ++i) Q(i, i) += q_position;
  const double q_ambiguity = config.ambiguity_process_noise_cycles2_per_s * dt;
  if (q_ambiguity > 0.0) {
    for (int i = 0; i < state.layout.num_ambiguities(); ++i) {
      Q(state.layout.num_pos_states() + i, state.layout.num_pos_states() + i) += q_ambiguity;
    }
  }

  // 残余电离层随机游走 Q_I = q_I * dt
  if (num_iono > 0 && config.ionosphere_rw_m2_per_s > 0.0) {
    const double q_iono = config.ionosphere_rw_m2_per_s * dt;
    for (int i = 0; i < num_iono; ++i) {
      Q(iono_base + i, iono_base + i) += q_iono;
    }
  }

  Eigen::MatrixXd next_P = F * state.covariance * F.transpose() + Q;
  next_P = 0.5 * (next_P + next_P.transpose());  // 对称化保护

  return FloatState{next_time, state.layout, next_x, next_P};
}

}  // namespace rtk::estimation
