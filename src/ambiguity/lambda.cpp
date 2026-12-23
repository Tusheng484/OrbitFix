#include "rtk/ambiguity/lambda.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Dense>

namespace rtk::ambiguity {

namespace {

// double 能无损表示整数的安全上限 2^53-1；超过该范围时从 int64_t
// 转换回 double 可能改变模糊度候选，必须在搜索入口拒绝。
constexpr double kMaxExactInteger = 9007199254740991.0;
constexpr double kSymmetryTol = 1e-12;
constexpr double kZeroPivotTol = 1e-14;

// 计算 int64_t 乘法 a*b，并在写入 out 前检查上下溢出。
inline bool safe_mul(int64_t a, int64_t b, int64_t& out) {
  if (a == 0 || b == 0) {
    out = 0;
    return true;
  }
  if (a > 0) {
    if (b > 0) {
      if (a > std::numeric_limits<int64_t>::max() / b) return false;
    } else {
      if (b < std::numeric_limits<int64_t>::min() / a) return false;
    }
  } else {
    if (b > 0) {
      if (a < std::numeric_limits<int64_t>::min() / b) return false;
    } else {
      if (a == std::numeric_limits<int64_t>::min() || b == std::numeric_limits<int64_t>::min()) return false;
      if (-a > std::numeric_limits<int64_t>::max() / (-b)) return false;
    }
  }
  out = a * b;
  return true;
}

// 计算 int64_t 加法 a+b；LAMBDA 的整型变换矩阵不能接受溢出结果。
inline bool safe_add(int64_t a, int64_t b, int64_t& out) {
  if ((b > 0 && a > std::numeric_limits<int64_t>::max() - b) ||
      (b < 0 && a < std::numeric_limits<int64_t>::min() - b)) {
    return false;
  }
  out = a + b;
  return true;
}

// 计算 int64_t 减法 a-b，并在写入 out 前检查上下溢出。
inline bool safe_sub(int64_t a, int64_t b, int64_t& out) {
  if ((b < 0 && a > std::numeric_limits<int64_t>::max() + b) ||
      (b > 0 && a < std::numeric_limits<int64_t>::min() + b)) {
    return false;
  }
  out = a - b;
  return true;
}

// 计算 c+a*b 的安全组合运算，供整型变换矩阵更新使用。
inline bool safe_mul_add(int64_t c, int64_t a, int64_t b, int64_t& out) {
  int64_t prod = 0;
  if (!safe_mul(a, b, prod)) return false;
  return safe_add(c, prod, out);
}

// 计算 c-a*b 的安全组合运算，供整型变换矩阵更新使用。
inline bool safe_mul_sub(int64_t c, int64_t a, int64_t b, int64_t& out) {
  int64_t prod = 0;
  if (!safe_mul(a, b, prod)) return false;
  return safe_sub(c, prod, out);
}

// Round only values whose integer result can be represented exactly by double
// and safely converted to int64_t. The tighter bound also keeps tree levels
// from silently skipping integers because of double spacing.
inline bool checked_round_to_int64(double value, int64_t& out) {
  if (!std::isfinite(value) || std::abs(value) > kMaxExactInteger) {
    return false;
  }
  const double rounded = std::round(value);
  if (std::abs(rounded) > kMaxExactInteger) {
    return false;
  }
  out = static_cast<int64_t>(rounded);
  return true;
}

// 对称正定协方差执行 LD 分解 Q=L^T*D*L；L 为单位下三角，D 的对角元必须
// 为正。分解方向与后续降相关和树搜索的条件分布递推保持一致。
bool factorize_ld(const Eigen::MatrixXd& Q, Eigen::MatrixXd& L, Eigen::VectorXd& D) {
  const int n = static_cast<int>(Q.rows());
  L.setIdentity(n, n);
  D.setZero(n);

  for (int i = n - 1; i >= 0; --i) {
    double d = Q(i, i);
    for (int k = i + 1; k < n; ++k) {
      d -= L(k, i) * L(k, i) * D(k);
    }
    if (d <= kZeroPivotTol || !std::isfinite(d)) {
      return false;
    }
    D(i) = d;

    for (int j = 0; j < i; ++j) {
      double sum = Q(i, j);
      for (int k = i + 1; k < n; ++k) {
        sum -= L(k, i) * D(k) * L(k, j);
      }
      L(i, j) = sum / d;
      if (!std::isfinite(L(i, j))) {
        return false;
      }
    }
  }
  return true;
}

// 对 L(i,j) 执行整数 Gauss 变换：取最近整数 mu，消去该下三角元素，
// 同步更新保持整数可逆的 Z 与 Z_inv，确保候选仍可回到原模糊度坐标。
bool integer_gauss(int i, int j, int n, Eigen::MatrixXd& L,
                   Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>& Z,
                   Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>& Z_inv) {
  const double mu_double = std::round(L(i, j));
  if (std::abs(mu_double) < 0.5) {
    return true;
  }
  if (std::abs(mu_double) > static_cast<double>(std::numeric_limits<int32_t>::max())) {
    return false;
  }
  const int64_t mu = static_cast<int64_t>(mu_double);

  // 更新 L 的第 j 列；只影响 k>=i 的下三角元素。
  for (int k = i; k < n; ++k) {
    L(k, j) -= mu_double * L(k, i);
  }

  // 更新整数变换 Z 的列 j，使 z=Z^T*a 的坐标关系保持不变。
  for (int k = 0; k < n; ++k) {
    int64_t val = 0;
    if (!safe_mul_sub(Z(k, j), mu, Z(k, i), val)) {
      return false;
    }
    Z(k, j) = val;
  }

  // 更新逆变换 Z_inv 的行 i，保证回代 a=Z_inv^T*z 与 Z 互为逆。
  for (int k = 0; k < n; ++k) {
    int64_t val = 0;
    if (!safe_mul_add(Z_inv(i, k), mu, Z_inv(j, k), val)) {
      return false;
    }
    Z_inv(i, k) = val;
  }

  return true;
}

// 交换相邻降相关坐标 j 与 j+1，并同步更新 L、D、Z、Z_inv。
void permute_coordinates(int j, double del, int n, Eigen::MatrixXd& L, Eigen::VectorXd& D,
                        Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>& Z,
                        Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>& Z_inv) {
  const double eta = D(j) / del;
  const double lam = D(j + 1) * L(j + 1, j) / del;
  D(j) = eta * D(j + 1);
  D(j + 1) = del;

  for (int k = 0; k <= j - 1; ++k) {
    const double a0 = L(j, k);
    const double a1 = L(j + 1, k);
    L(j, k) = -L(j + 1, j) * a0 + a1;
    L(j + 1, k) = eta * a0 + lam * a1;
  }
  L(j + 1, j) = lam;

  for (int k = j + 2; k < n; ++k) {
    std::swap(L(k, j), L(k, j + 1));
  }

  // Z 的列交换对应整数坐标置换。
  for (int k = 0; k < n; ++k) {
    std::swap(Z(k, j), Z(k, j + 1));
  }

  // Z_inv 的行交换与上述列交换互为配套。
  for (int k = 0; k < n; ++k) {
    std::swap(Z_inv(j, k), Z_inv(j + 1, k));
  }
}

// 执行完整 LAMBDA 降相关：反复做整数 Gauss 变换和相邻坐标置换，
// 让条件方差更适合枚举，并保持整型变换可逆。
bool lambda_reduction(Eigen::MatrixXd& L, Eigen::VectorXd& D,
                      Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>& Z,
                      Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>& Z_inv) {
  const int n = static_cast<int>(D.size());
  if (n <= 1) {
    return true;
  }

  int j = n - 2;
  int k = n - 2;

  while (j >= 0) {
    if (j <= k) {
      for (int i = j + 1; i < n; ++i) {
        if (!integer_gauss(i, j, n, L, Z, Z_inv)) {
          return false;
        }
      }
    }

    const double del = D(j) + L(j + 1, j) * L(j + 1, j) * D(j + 1);
    if (del + 1e-6 < D(j + 1)) {
      permute_coordinates(j, del, n, L, D, Z, Z_inv);
      k = j;
      j = n - 2;
    } else {
      --j;
    }
  }

  // 最后一遍 Gauss 扫描把剩余下三角元素约束到 |L(i,j)|<=0.5，
  // 避免循环退出时残留可继续消去的相关项。
  for (int jj = n - 2; jj >= 0; --jj) {
    for (int ii = jj + 1; ii < n; ++ii) {
      if (!integer_gauss(ii, jj, n, L, Z, Z_inv)) {
        return false;
      }
    }
  }

  return true;
}

}  // namespace

SearchResult lambda_search(const Eigen::VectorXd& a,
                          const Eigen::MatrixXd& Qaa,
                          const SearchOptions& options) {
  SearchResult result;
  result.status = SearchStatus::InvalidInput;

  const int n = static_cast<int>(a.size());
  if (n <= 0 || Qaa.rows() != n || Qaa.cols() != n || options.max_nodes == 0) {
    return result;
  }

  // 入口检查：估计值必须有限，且每个元素能在 double 中精确表示为整数附近值。
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(a(i)) || std::abs(a(i)) > kMaxExactInteger) {
      return result;
    }
  }

  // Remove the large integer origin before applying Z^T. This keeps the
  // transformed search center small and preserves fractional offsets even
  // when the original ambiguities are around 1e13 or larger.
  std::vector<int64_t> integer_base(static_cast<std::size_t>(n), 0);
  Eigen::VectorXd centered_a(n);
  for (int i = 0; i < n; ++i) {
    int64_t rounded = 0;
    if (!checked_round_to_int64(a(i), rounded)) {
      return result;
    }
    integer_base[static_cast<std::size_t>(i)] = rounded;
    centered_a(i) = a(i) - static_cast<double>(rounded);
  }

  // 协方差必须有限且对称；容差按最大元素缩放，避免量纲大小影响判定。
  double max_val = 1.0;
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      if (!std::isfinite(Qaa(i, j))) {
        return result;
      }
      max_val = std::max(max_val, std::abs(Qaa(i, j)));
    }
  }

  const double asym_tol = kSymmetryTol * max_val;
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      if (std::abs(Qaa(i, j) - Qaa(j, i)) > asym_tol) {
        return result;
      }
    }
  }

  // LLT 只用于确认 Qaa 正定并为最终原坐标代价提供稳定求解。
  const Eigen::LLT<Eigen::MatrixXd> llt(Qaa);
  if (llt.info() != Eigen::Success) {
    result.status = SearchStatus::NumericFailure;
    return result;
  }
  for (int i = 0; i < n; ++i) {
    if (llt.matrixL()(i, i) <= 0.0) {
      result.status = SearchStatus::NumericFailure;
      return result;
    }
  }

  // 转为搜索使用的 Qaa=L^T*D*L 形式。
  Eigen::MatrixXd L;
  Eigen::VectorXd D;
  if (!factorize_ld(Qaa, L, D)) {
    result.status = SearchStatus::NumericFailure;
    return result;
  }

  // 初始化整数变换及其逆矩阵；两者均从单位阵开始。
  Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic> Z =
      Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>::Identity(n, n);
  Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic> Z_inv =
      Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>::Identity(n, n);

  // 对协方差做整数降相关；失败表示数值分解或整型变换发生溢出。
  if (!lambda_reduction(L, D, Z, Z_inv)) {
    result.status = SearchStatus::NumericFailure;
    return result;
  }

  // 将中心化后的估计变换到降相关坐标 z_hat=Z^T*(a-integer_base)。
  Eigen::VectorXd z_hat(n);
  for (int i = 0; i < n; ++i) {
    double sum = 0.0;
    for (int k = 0; k < n; ++k) {
      sum += static_cast<double>(Z(k, i)) * centered_a(k);
    }
    z_hat(i) = sum;
    if (!std::isfinite(z_hat(i))) {
      result.status = SearchStatus::NumericFailure;
      return result;
    }
  }

  // 深度优先整数树搜索的工作数组：dist 为部分距离，zb 为条件中心，
  // z 为当前整数，step 为 Schnorr-Euchner 枚举步长，S 保存条件修正项。
  std::vector<double> dist(n, 0.0);
  Eigen::MatrixXd S = Eigen::MatrixXd::Zero(n, n);
  std::vector<double> zb(n, 0.0);
  std::vector<int64_t> z(n, 0);
  std::vector<int64_t> step(n, 0);

  int k = n - 1;
  dist[k] = 0.0;
  zb[k] = z_hat(k);
  if (!checked_round_to_int64(zb[k], z[k])) {
    result.status = SearchStatus::NumericFailure;
    return result;
  }
  double y = zb[k] - static_cast<double>(z[k]);
  step[k] = (y <= 0.0) ? -1 : 1;

  double maxdist = 1e99;
  std::uint64_t visited_nodes = 0;

  struct FoundCandidate {
    IntegerCandidate cand;
    std::vector<int64_t> integer_cycles;
    double dist_z = 0.0;
  };
  std::vector<FoundCandidate> found;

  while (true) {
    if (visited_nodes >= options.max_nodes) {
      result.status = SearchStatus::SearchIncomplete;
      result.visited_nodes = visited_nodes;
      result.candidates.clear();
      return result;
    }
    visited_nodes++;

    const double newdist = dist[k] + (y * y) / D(k);

    if (newdist < maxdist || std::abs(newdist - maxdist) < 1e-12) {
      if (k != 0) {
        // 当前节点仍在候选半径内，沿条件分布递归到下一层 k-1。
        k--;
        dist[k] = newdist;
        for (int i = 0; i <= k; ++i) {
          S(k, i) = S(k + 1, i) + (static_cast<double>(z[k + 1]) - zb[k + 1]) * L(k + 1, i);
        }
        zb[k] = z_hat(k) + S(k, k);
        if (!checked_round_to_int64(zb[k], z[k])) {
          result.status = SearchStatus::NumericFailure;
          result.visited_nodes = visited_nodes;
          return result;
        }
        y = zb[k] - static_cast<double>(z[k]);
        step[k] = (y <= 0.0) ? -1 : 1;
      } else {
        // 到达叶节点得到一个局部 z 候选；用整数逆变换恢复相对中心的
        // 偏移，再加回原始整数中心，整个候选重建过程保持在 int64_t 中。
        std::vector<int64_t> offset(static_cast<std::size_t>(n), 0);
        std::vector<int64_t> integer_cycles(static_cast<std::size_t>(n), 0);
        bool overflow_err = false;
        for (int i = 0; i < n; ++i) {
          int64_t delta = 0;
          for (int l = 0; l < n; ++l) {
            if (!safe_mul_add(delta, Z_inv(l, i), z[l], delta)) {
              overflow_err = true;
              break;
            }
          }
          if (overflow_err) {
            break;
          }
          offset[static_cast<std::size_t>(i)] = delta;
          if (!safe_add(integer_base[static_cast<std::size_t>(i)], delta,
                        integer_cycles[static_cast<std::size_t>(i)]) ||
              std::abs(static_cast<double>(integer_cycles[static_cast<std::size_t>(i)])) >
                  kMaxExactInteger) {
            overflow_err = true;
            break;
          }
        }

        if (overflow_err) {
          result.status = SearchStatus::NumericFailure;
          result.visited_nodes = visited_nodes;
          return result;
        }

        // 精确验证 Z^T*offset==z，避免将大整数中心重新乘入变换坐标。
        for (int i = 0; i < n; ++i) {
          int64_t check_z = 0;
          for (int l = 0; l < n; ++l) {
            if (!safe_mul_add(check_z, Z(l, i), offset[static_cast<std::size_t>(l)], check_z)) {
              overflow_err = true;
              break;
            }
          }
          if (overflow_err || check_z != z[i]) {
            result.status = SearchStatus::NumericFailure;
            result.visited_nodes = visited_nodes;
            return result;
          }
        }

        // 在中心化坐标中用 Qaa 的 LLT 计算原始空间精确代价，避免大数相减。
        Eigen::VectorXd diff(n);
        Eigen::VectorXd a_cand(n);
        for (int i = 0; i < n; ++i) {
          a_cand(i) = static_cast<double>(integer_cycles[static_cast<std::size_t>(i)]);
          diff(i) = static_cast<double>(offset[static_cast<std::size_t>(i)]) - centered_a(i);
        }
        const Eigen::VectorXd sol = llt.matrixL().solve(diff);
        const double exact_cost = sol.squaredNorm();
        if (!std::isfinite(exact_cost)) {
          result.status = SearchStatus::NumericFailure;
          result.visited_nodes = visited_nodes;
          return result;
        }

        FoundCandidate fc;
        fc.cand.cycles = a_cand;
        fc.cand.cost = exact_cost;
        fc.integer_cycles = integer_cycles;
        fc.dist_z = newdist;

        // 用 int64_t 候选坐标精确去重；浮点相对容差会合并大数附近的邻整数。
        bool exists = false;
        for (const auto& item : found) {
          if (item.integer_cycles == integer_cycles) {
            exists = true;
            break;
          }
        }

        if (!exists) {
          found.push_back(fc);
          std::sort(found.begin(), found.end(),
                    [](const FoundCandidate& lhs, const FoundCandidate& rhs) {
                      if (std::abs(lhs.cand.cost - rhs.cand.cost) > 1e-11) {
                        return lhs.cand.cost < rhs.cand.cost;
                      }
                      return std::lexicographical_compare(
                          lhs.integer_cycles.begin(), lhs.integer_cycles.end(),
                          rhs.integer_cycles.begin(), rhs.integer_cycles.end());
                    });

          if (found.size() > 2) {
            found.resize(2);
          }

          if (found.size() == 2) {
            maxdist = std::max(found[1].dist_z, found[1].cand.cost) + 1e-11;
          }
        }

        // 叶节点处理完毕，按 Schnorr-Euchner 顺序枚举 level 0 的下一个整数。
        int64_t next_z = 0;
        if (!safe_add(z[0], step[0], next_z) ||
            std::abs(static_cast<double>(next_z)) > kMaxExactInteger) {
          result.status = SearchStatus::NumericFailure;
          result.visited_nodes = visited_nodes;
          return result;
        }
        z[0] = next_z;
        y = zb[0] - static_cast<double>(z[0]);
        step[0] = -step[0] - ((step[0] <= 0) ? -1 : 1);
      }
    } else {
      // 当前部分距离超出保留半径，剪枝并回溯到上一层。
      if (k == n - 1) {
        // 根层也无法继续，说明保留半径内的分支已经遍历完毕。
        break;
      }
      k++;
      int64_t next_z = 0;
      if (!safe_add(z[k], step[k], next_z) ||
          std::abs(static_cast<double>(next_z)) > kMaxExactInteger) {
        result.status = SearchStatus::NumericFailure;
        result.visited_nodes = visited_nodes;
        return result;
      }
      z[k] = next_z;
      y = zb[k] - static_cast<double>(z[k]);
      step[k] = -step[k] - ((step[k] <= 0) ? -1 : 1);
    }
  }

  if (found.size() < 2) {
    result.status = SearchStatus::NumericFailure;
    result.visited_nodes = visited_nodes;
    return result;
  }

  result.status = SearchStatus::Complete;
  result.visited_nodes = visited_nodes;
  result.candidates.resize(2);
  result.candidates[0] = found[0].cand;
  result.candidates[1] = found[1].cand;
  return result;
}

}  // namespace rtk::ambiguity
