#ifndef RTK_AMBIGUITY_LAMBDA_HPP_
#define RTK_AMBIGUITY_LAMBDA_HPP_

#include <cstdint>
#include <vector>
#include <Eigen/Core>

namespace rtk::ambiguity {

/** LAMBDA 整数搜索的执行状态。
 * `SearchIncomplete` 表示节点预算耗尽，不能把它当作“没有可行整数解”。
 */
enum class SearchStatus {
  Complete,
  InvalidInput,
  NumericFailure,
  SearchIncomplete
};

/** 整数搜索的资源上限。`max_nodes` 是实际访问的搜索树节点数上限，
 * 用于限制病态协方差或高维候选集导致的运行时间。 */
struct SearchOptions {
  std::uint64_t max_nodes = 100000;
};

/** 一个整数模糊度候选及其原始坐标空间代价。
 * `cycles` 长度为整数搜索维度，`cost` 为 (a_hat-a)^T Qaa^-1 (a_hat-a)。
 */
struct IntegerCandidate {
  Eigen::VectorXd cycles;
  double cost = 0.0;
};

/** LAMBDA 搜索结果；正常完成时至少返回代价最小的两个候选。 */
struct SearchResult {
  SearchStatus status = SearchStatus::InvalidInput;
  std::vector<IntegerCandidate> candidates;
  std::uint64_t visited_nodes = 0;
};

/** 在协方差 Qaa 下搜索最接近浮点估计 a 的两个整数候选。
 * 输入 a 为 n×1，Qaa 为 n×n 对称正定矩阵；函数只读输入，不改变调用方
 * 的状态。a 的分量绝对值必须不大于 2^53-1，以保证候选整数在 double 中
 * 精确可表示。搜索会先移除整数中心，再做整数可逆变换和降相关，最后回到
 * 原始模糊度顺序计算代价。
 */
SearchResult lambda_search(const Eigen::VectorXd& a,
                          const Eigen::MatrixXd& Qaa,
                          const SearchOptions& options = {});

}  // namespace rtk::ambiguity

#endif  // RTK_AMBIGUITY_LAMBDA_HPP_
