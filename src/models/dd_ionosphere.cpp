#include "rtk/models/dd_ionosphere.hpp"

namespace rtk::models {

ArcInitCovariance compute_single_target_arc_init_covariance(
    double var_dd_p1, double var_dd_p2,
    double var_dd_l1, double var_dd_l2,
    double lambda1, double lambda2,
    double gamma, double variance_i) {
  // 构造雅可比矩阵 J（3 x 5）。输出按 [a1, a2, I]^T，输入按
  // [DD(P1), DD(P2), DD(L1), DD(L2), I]^T；所有 DD 量均为米制。
  // a1 = (L1 - P1)/lambda1 + 2*I/lambda1
  // a2 = (L2 - P2)/lambda2 + 2*gamma*I/lambda2
  // I = I
  Eigen::Matrix<double, 3, 5> J = Eigen::Matrix<double, 3, 5>::Zero();
  J(0, 0) = -1.0 / lambda1;
  J(0, 2) = 1.0 / lambda1;
  J(0, 4) = 2.0 / lambda1;

  J(1, 1) = -1.0 / lambda2;
  J(1, 3) = 1.0 / lambda2;
  J(1, 4) = (2.0 * gamma) / lambda2;

  J(2, 4) = 1.0;

  // 当前随机模型按四个观测方差和电离层先验方差取对角阵，不在此处引入
  // 码/相位交叉协方差。
  Eigen::Matrix<double, 5, 1> diag_r;
  diag_r << var_dd_p1, var_dd_p2, var_dd_l1, var_dd_l2, variance_i;
  Eigen::Matrix<double, 5, 5> Q_meas = diag_r.asDiagonal();

  // 通过线性变换传播协方差，返回矩阵按 [a1, a2, I] 顺序排列。
  ArcInitCovariance res;
  res.covariance = J * Q_meas * J.transpose();
  return res;
}

}  // namespace rtk::models
