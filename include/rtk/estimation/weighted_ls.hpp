#pragma once

#include <Eigen/Core>
#include <stdexcept>
#include <string>

namespace rtk::estimation {

class RankDeficientError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

class NumericFailureError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/** 加权线性拟合的解、协方差和统计量。
 * `correction` 长度为设计矩阵列数 n；`covariance` 为 n×n 的绝对协方差，
 * 与输入观测协方差使用同一单位体系；`rank`、`dof` 和 `weighted_sse`
 * 分别表示数值秩、自由度和白化残差平方和。
 */
struct LinearFit {
  Eigen::VectorXd correction;
  Eigen::MatrixXd covariance;
  int rank = 0;
  int dof = 0;
  double weighted_sse = 0.0;
  int prior_rows = 0;
  double prior_weighted_sse = 0.0;
};

/**
 * 加权最小二乘求解器 (Weighted Least Squares via Whitening + ColPivHouseholderQR)。
 *
 * 观测模型为 y = H * dx + e，其中 H 为 m×n，y 为 m×1，R 为 m×m；
 * m >= n 且 R 必须对称正定。该接口只求解一次线性增量，不负责非线性
 * 迭代或粗差筛选。
 * 1. 对 R 实施 Cholesky 分解: R = L * L^T。若非正定抛出 NumericFailureError。
 * 2. 三角前向求解白化观测与设计矩阵: \tilde{H} = L^{-1} H, \tilde{y} = L^{-1} y。
 * 3. 对 \tilde{H} 做列主元 Householder QR 分解: \tilde{H} P = Q R_1 (相对秩阈值 1e-10)。
 * 4. 满秩检查: 若 rank < n 则抛出 RankDeficientError。
 * 5. 三角求解增量解: \delta x = P R_1^{-1} Q_1^T \tilde{y}。
 * 6. 协方差恢复: Cov = P R_1^{-1} (R_1^{-1})^T P^T。
 *    注意：R 已为绝对方差，协方差矩阵不乘以方差因子。
 * 7. 计算加权残差平方和 weighted_sse 与自由度 dof = m - rank。
 */
LinearFit weighted_ls(const Eigen::MatrixXd& H,
                      const Eigen::VectorXd& y,
                      const Eigen::MatrixXd& R);

}  // namespace rtk::estimation
