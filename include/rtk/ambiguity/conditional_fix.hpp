#ifndef RTK_AMBIGUITY_CONDITIONAL_FIX_HPP_
#define RTK_AMBIGUITY_CONDITIONAL_FIX_HPP_

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "rtk/estimation/state_layout.hpp"

namespace rtk::ambiguity {

/** 将选定整数模糊度条件化后的状态快照。
 * `x` 和 `covariance` 与输入 FloatState 使用同一列布局；被固定列的方差
 * 和与其它列的交叉协方差置零，`conditioned_columns` 记录其原始全状态列号。
 */
struct ConditionalFix {
  Eigen::VectorXd x;
  Eigen::MatrixXd covariance;
  std::vector<int> conditioned_columns;
};

/**
 * 根据固定整数模糊度条件化其余状态。
 *
 * 数学形式为：
 *   bfix = bhat - Qba * solve(Qaa, ahat - a_int)
 *   Qbb,fix = Qbb - Qba * solve(Qaa, Qab)
 *
 * 其中 b 包括位置、速度及未固定的其它状态，a 只包括 `columns` 指定的
 * 载波模糊度；Qaa 必须正定。
 * 对整数状态 a，其条件方差和与其它状态的交叉协方差置为 0。
 *
 * @param state 输入浮点状态（只读）
 * @param columns 要条件化的模糊度全状态列号
 * @param integers 与 columns 同序的整数值
 * @return 成功返回 ConditionalFix；维度、秩或有限性检查失败时返回空值
 */
std::optional<ConditionalFix> condition_on_integers(
    const estimation::FloatState& state,
    const std::vector<int>& columns,
    const Eigen::VectorXd& integers);

}  // namespace rtk::ambiguity

#endif  // RTK_AMBIGUITY_CONDITIONAL_FIX_HPP_
