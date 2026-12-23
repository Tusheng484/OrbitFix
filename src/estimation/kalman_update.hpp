#pragma once

#include <Eigen/Dense>
#include <Eigen/SparseCore>

namespace rtk::estimation::detail {

// DD rows touch only a few states. Keep every nonzero, including tiny LOS terms.
using ObservationMatrix = Eigen::SparseMatrix<double, Eigen::RowMajor>;

struct Innovation {
  Eigen::MatrixXd hp_minus_ct;
  Eigen::MatrixXd covariance;
};

inline Innovation innovation(const ObservationMatrix& h, const Eigen::MatrixXd& p,
                             const Eigen::MatrixXd& r, const Eigen::MatrixXd* c = nullptr) {
  Innovation result{h * p, r};
  result.covariance.noalias() += result.hp_minus_ct * h.transpose();
  if (c) {
    const Eigen::MatrixXd hc = h * *c;
    result.covariance -= hc + hc.transpose();
    result.hp_minus_ct -= c->transpose();
  }
  auto& s = result.covariance;
  s = (0.5 * (s + s.transpose())).eval();
  return result;
}

inline Eigen::MatrixXd joseph(const ObservationMatrix& h, const Eigen::MatrixXd& p,
                              const Eigen::MatrixXd& r, const Eigen::MatrixXd& k,
                              const Eigen::MatrixXd* c = nullptr) {
  Eigen::MatrixXd a = Eigen::MatrixXd::Identity(p.rows(), p.cols());
  a.noalias() -= k * h;
  Eigen::MatrixXd post = a * p * a.transpose();
  const ObservationMatrix noise = r.sparseView();
  const Eigen::MatrixXd kr = k * noise;
  post.noalias() += kr * k.transpose();
  if (c) {
    const Eigen::MatrixXd cross = a * *c * k.transpose();
    post += cross + cross.transpose();
  }
  return 0.5 * (post + post.transpose());
}

inline Eigen::VectorXd projected_variances(const Eigen::MatrixXd& map,
                                           const Eigen::MatrixXd& covariance) {
  const Eigen::MatrixXd product = map * covariance;
  return (product.array() * map.array()).rowwise().sum();
}

}  // namespace rtk::estimation::detail
