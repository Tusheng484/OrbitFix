#include "rtk/ambiguity/conditional_fix.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Dense>

namespace rtk::ambiguity {

namespace {

constexpr double kSymmetryTol = 1e-12;
constexpr double kIntegerTol = 1e-9;

}  // namespace

std::optional<ConditionalFix> condition_on_integers(
    const estimation::FloatState& state,
    const std::vector<int>& columns,
    const Eigen::VectorXd& integers) {
  const int n = static_cast<int>(state.x.size());
  if (n <= 0 || state.covariance.rows() != n || state.covariance.cols() != n) {
    return std::nullopt;
  }

  const int m = static_cast<int>(columns.size());
  if (m <= 0 || integers.size() != m) {
    return std::nullopt;
  }

  const int num_pos = state.layout.num_pos_states();
  const int num_amb = state.layout.num_ambiguities();
  const int total_layout_states = state.layout.size();

  // 只允许条件化载波模糊度子集（1<=m<=num_amb），且向量/协方差维度
  // 必须与 StateLayout 完全一致；电离层和运动状态不能被误当成整数列。
  if (m <= 0 || m > num_amb || n != total_layout_states) {
    return std::nullopt;
  }

  // 列号必须落在模糊度连续区间内且不重复，避免 Qaa 抽取时改变列对应关系。
  std::unordered_set<int> seen_cols;
  for (int col : columns) {
    if (col < num_pos || col >= num_pos + num_amb) {
      return std::nullopt;  // 越界或指向位置、速度、电离层等非整数状态。
    }
    if (!seen_cols.insert(col).second) {
      return std::nullopt;  // 重复列会使条件子块退化。
    }
  }

  // 固定值必须有限，并在 kIntegerTol 内等于其四舍五入值。
  for (int i = 0; i < m; ++i) {
    if (!std::isfinite(integers(i))) {
      return std::nullopt;
    }
    const double rounded = std::round(integers(i));
    if (std::abs(integers(i) - rounded) > kIntegerTol) {
      return std::nullopt;
    }
  }

  // 状态向量和完整协方差先做有限性检查，同时记录协方差尺度用于对称性容差。
  double max_cov = 1.0;
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(state.x(i))) {
      return std::nullopt;
    }
    for (int j = 0; j < n; ++j) {
      if (!std::isfinite(state.covariance(i, j))) {
        return std::nullopt;
      }
      max_cov = std::max(max_cov, std::abs(state.covariance(i, j)));
    }
  }

  // 条件公式假设协方差对称；按最大元素缩放的容差允许有限浮点舍入误差。
  const double sym_tol = kSymmetryTol * max_cov;
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      if (std::abs(state.covariance(i, j) - state.covariance(j, i)) > sym_tol) {
        return std::nullopt;
      }
    }
  }

  // 将状态按调用方给出的列划分为非整数块 b 和待固定整数块 a。
  std::vector<int> b_indices;
  b_indices.reserve(static_cast<std::size_t>(n - m));
  for (int i = 0; i < n; ++i) {
    if (seen_cols.find(i) == seen_cols.end()) {
      b_indices.push_back(i);
    }
  }
  const int num_b = static_cast<int>(b_indices.size());
  if (num_b != n - m) {
    return std::nullopt;
  }

  // 提取 a_hat、b_hat 以及 Qaa、Qbb、Qba；这些块的行列顺序严格对应
  // columns 和 b_indices，后续条件化结果再写回原始全状态列号。
  Eigen::VectorXd a_hat(m);
  for (int i = 0; i < m; ++i) {
    a_hat(i) = state.x(columns[static_cast<std::size_t>(i)]);
  }

  Eigen::VectorXd b_hat(num_b);
  for (int i = 0; i < num_b; ++i) {
    b_hat(i) = state.x(b_indices[static_cast<std::size_t>(i)]);
  }

  Eigen::MatrixXd Qaa(m, m);
  for (int i = 0; i < m; ++i) {
    for (int j = 0; j < m; ++j) {
      Qaa(i, j) = state.covariance(columns[static_cast<std::size_t>(i)],
                                   columns[static_cast<std::size_t>(j)]);
    }
  }

  Eigen::MatrixXd Qbb(num_b, num_b);
  for (int i = 0; i < num_b; ++i) {
    for (int j = 0; j < num_b; ++j) {
      Qbb(i, j) = state.covariance(b_indices[static_cast<std::size_t>(i)],
                                   b_indices[static_cast<std::size_t>(j)]);
    }
  }

  Eigen::MatrixXd Qba(num_b, m);
  for (int i = 0; i < num_b; ++i) {
    for (int j = 0; j < m; ++j) {
      Qba(i, j) = state.covariance(b_indices[static_cast<std::size_t>(i)],
                                   columns[static_cast<std::size_t>(j)]);
    }
  }

  // Qaa 必须正定；LLT 既作为可解性检查，也避免显式求逆带来的数值放大。
  const Eigen::LLT<Eigen::MatrixXd> llt_aa(Qaa);
  if (llt_aa.info() != Eigen::Success) {
    return std::nullopt;
  }
  for (int i = 0; i < m; ++i) {
    if (llt_aa.matrixL()(i, i) <= 0.0) {
      return std::nullopt;
    }
  }

  // 按条件高斯分布公式计算非整数状态的均值修正。
  const Eigen::VectorXd delta_a = a_hat - integers;
  const Eigen::VectorXd correction_b = Qba * llt_aa.solve(delta_a);
  const Eigen::VectorXd b_fix = b_hat - correction_b;

  // 计算条件协方差 Qbb|a = Qbb-Qba*Qaa^{-1}*Qab，保留 b 内部相关性。
  const Eigen::MatrixXd Qba_trans = Qba.transpose();
  const Eigen::MatrixXd Q_red = Qba * llt_aa.solve(Qba_trans);
  Eigen::MatrixXd Qbb_fix = Qbb - Q_red;

  // 乘法和减法会产生微小非对称项；用临时表达式对称化，避免 Eigen 别名问题。
  Qbb_fix = (0.5 * (Qbb_fix + Qbb_fix.transpose())).eval();

  // 条件均值和协方差必须仍为有限值。
  for (int i = 0; i < num_b; ++i) {
    if (!std::isfinite(b_fix(i))) {
      return std::nullopt;
    }
    for (int j = 0; j < num_b; ++j) {
      if (!std::isfinite(Qbb_fix(i, j))) {
        return std::nullopt;
      }
    }
  }

  // 条件后的非整数块仍需正定；否则不能发布会破坏滤波器数值稳定性的状态。
  const Eigen::LLT<Eigen::MatrixXd> llt_bb(Qbb_fix);
  if (llt_bb.info() != Eigen::Success) {
    return std::nullopt;
  }
  for (int i = 0; i < num_b; ++i) {
    if (llt_bb.matrixL()(i, i) <= 0.0) {
      return std::nullopt;
    }
  }

  // 创建与原始状态同维的输出；整数列先置零，随后写入固定值。
  ConditionalFix fix;
  fix.x = Eigen::VectorXd::Zero(n);
  fix.covariance = Eigen::MatrixXd::Zero(n, n);
  fix.conditioned_columns = columns;

  // 回填非整数列及其完整条件协方差块。
  for (int i = 0; i < num_b; ++i) {
    const int idx_i = b_indices[static_cast<std::size_t>(i)];
    fix.x(idx_i) = b_fix(i);
    for (int j = 0; j < num_b; ++j) {
      const int idx_j = b_indices[static_cast<std::size_t>(j)];
      fix.covariance(idx_i, idx_j) = Qbb_fix(i, j);
    }
  }

  // 写入精确整数值；固定列方差和交叉协方差保持为零，表示已被条件化。
  for (int i = 0; i < m; ++i) {
    const int idx_col = columns[static_cast<std::size_t>(i)];
    fix.x(idx_col) = std::round(integers(i));
  }

  return fix;
}

}  // namespace rtk::ambiguity
