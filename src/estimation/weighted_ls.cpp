#include "rtk/estimation/weighted_ls.hpp"

#include <Eigen/Cholesky>
#include <Eigen/QR>

namespace rtk::estimation {

LinearFit weighted_ls(const Eigen::MatrixXd& H,
                      const Eigen::VectorXd& y,
                      const Eigen::MatrixXd& R) {
  // H 为 m×n 设计矩阵，y 为 m×1 观测残差，R 为 m×m 观测协方差。
  // 尺寸、有限性和对称性在分解前检查；正定性与秩由后续 LLT/QR 再判定。
  const auto m = H.rows();
  const auto n = H.cols();

  if (y.rows() != m || R.rows() != m || R.cols() != m) {
    throw NumericFailureError("weighted_ls: dimension mismatch between H, y, R");
  }
  if (m < n) {
    throw RankDeficientError("weighted_ls: fewer rows than columns (m=" +
                             std::to_string(m) + " < n=" + std::to_string(n) + ")");
  }
  if (!H.allFinite() || !y.allFinite() || !R.allFinite()) {
    throw NumericFailureError("weighted_ls: non-finite values in H, y, or R");
  }
  if (!R.isApprox(R.transpose(), 1e-12)) {
    throw NumericFailureError("weighted_ls: covariance matrix R is not symmetric");
  }

  // 1. LLT 分解 R=L*L^T。R 的正定性意味着观测噪声每个线性组合都有
  // 正方差；非正定输入不能安全白化，直接归为数值失败。
  Eigen::LLT<Eigen::MatrixXd> llt(R);
  if (llt.info() != Eigen::Success) {
    throw NumericFailureError("weighted_ls: covariance matrix R is not positive definite");
  }
  const Eigen::MatrixXd L = llt.matrixL();

  // 2. 通过两个下三角解得到白化系统 L*H~=H、L*y~=y，避免显式计算 R^-1。
  const Eigen::MatrixXd tilde_H = L.triangularView<Eigen::Lower>().solve(H);
  const Eigen::VectorXd tilde_y = L.triangularView<Eigen::Lower>().solve(y);

  // 3. 对白化设计矩阵做列主元 Householder QR：H~*P=Q*R1。
  // 列主元同时给出数值秩和列置换，能识别几何或参数不可观的问题。
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(tilde_H);
  qr.setThreshold(1e-10);
  const int rank = static_cast<int>(qr.rank());
  if (rank < n) {
    throw RankDeficientError("weighted_ls: rank deficient (rank=" +
                             std::to_string(rank) + " < n=" + std::to_string(n) + ")");
  }

  // 4. QR 回代得到增量；Eigen 的 solve 已处理列置换，不手工求逆 R1。
  const Eigen::VectorXd correction = qr.solve(tilde_y);

  // 5. 由 R1 的逆因子恢复绝对协方差，并按 P 映回原始参数列顺序。
  const Eigen::MatrixXd R1 = qr.matrixQR().topRows(n).triangularView<Eigen::Upper>();
  const Eigen::MatrixXd R1_inv =
      R1.triangularView<Eigen::Upper>().solve(Eigen::MatrixXd::Identity(n, n));
  const Eigen::MatrixXd C_unpermuted = R1_inv * R1_inv.transpose();
  const Eigen::MatrixXd covariance =
      qr.colsPermutation() * C_unpermuted * qr.colsPermutation().transpose();

  // 6. 白化残差 e~=y~-H~*dx，其平方范数等于
  // (y-H*dx)^T*R^-1*(y-H*dx)，即当前拟合解的加权残差平方和。
  const Eigen::VectorXd res_whitened = tilde_y - tilde_H * correction;
  const double weighted_sse = res_whitened.squaredNorm();
  const int dof = static_cast<int>(m - n);

  LinearFit fit;
  fit.correction = correction;
  fit.covariance = covariance;
  fit.rank = rank;
  fit.dof = dof;
  fit.weighted_sse = weighted_sse;
  return fit;
}

}  // namespace rtk::estimation
