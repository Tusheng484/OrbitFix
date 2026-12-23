#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::estimation {

/** 单历元解的处理阶段。`Float` 表示浮点模糊度解，`Fixed` 表示整数
 * 模糊度已通过固定及验后门禁；`Invalid` 表示没有可交付的位置解。 */
enum class SolutionStatus {
  Invalid,
  Spp,
  Dgnss,
  Float,
  Fixed
};

inline std::string_view to_string(SolutionStatus status) noexcept {
  switch (status) {
    case SolutionStatus::Invalid:
      return "invalid";
    case SolutionStatus::Spp:
      return "spp";
    case SolutionStatus::Dgnss:
      return "dgnss";
    case SolutionStatus::Float:
      return "float";
    case SolutionStatus::Fixed:
      return "fixed";
  }
  return "unknown";
}

/** 解算或数据流程拒绝历元的稳定原因码。一个解可以同时携带多个原因，
 * `to_string` 的返回值用于诊断输出，属于对外兼容接口。 */
enum class Reason {
  BaseMissing,
  TimeMismatch,
  PairTimeout,
  Duplicate,
  Conflict,
  LateEpoch,
  BufferEvicted,
  EphemerisUnavailable,
  MissingDualCode,
  MissingCode,
  InsufficientGeometry,
  RankDeficient,
  NotConverged,
  NumericFailure,
  SeedMissing,
  QualityRejected,
  SppGeoExcluded,
  Reset,
  Initializing,
  UnsupportedSignal
};

inline std::string_view to_string(Reason reason) noexcept {
  switch (reason) {
    case Reason::BaseMissing:
      return "base_missing";
    case Reason::TimeMismatch:
      return "time_mismatch";
    case Reason::PairTimeout:
      return "pair_timeout";
    case Reason::Duplicate:
      return "duplicate";
    case Reason::Conflict:
      return "conflict";
    case Reason::LateEpoch:
      return "late_epoch";
    case Reason::BufferEvicted:
      return "buffer_evicted";
    case Reason::EphemerisUnavailable:
      return "ephemeris_unavailable";
    case Reason::MissingDualCode:
      return "missing_dual_code";
    case Reason::MissingCode:
      return "missing_code";
    case Reason::InsufficientGeometry:
      return "insufficient_geometry";
    case Reason::RankDeficient:
      return "rank_deficient";
    case Reason::NotConverged:
      return "not_converged";
    case Reason::NumericFailure:
      return "numeric_failure";
    case Reason::SeedMissing:
      return "seed_missing";
    case Reason::QualityRejected:
      return "quality_rejected";
    case Reason::SppGeoExcluded:
      return "spp_geo_excluded";
    case Reason::Reset:
      return "reset";
    case Reason::Initializing:
      return "initializing";
    case Reason::UnsupportedSignal:
      return "unsupported_signal";
  }
  return "unknown";
}

/** 当前历元的拟合统计量。`weighted_sse` 是白化残差平方和（无量纲），
 * `dof` 是自由度；RMS 字段使用米，PDOP 是未加权几何因子。 */
struct FitStatistics {
  int rows = 0;
  int rank = 0;
  int dof = 0;
  double weighted_sse = 0.0;
  int prior_rows = 0;
  double prior_weighted_sse = 0.0;
  std::optional<double> variance_factor;
  std::optional<double> code_rms_m;
  std::optional<double> phase_rms_m;
  std::optional<double> spp_pdop;
};

/** 单个双差组的固定资格和固定结果诊断。`satellite_count` 包括参考星，
 * `integer_dimension` 只统计送入整数搜索的模糊度维数。 */
struct GroupSolutionDiagnostics {
  std::string group;
  std::optional<core::SatelliteId> reference;
  int satellite_count = 0;
  int integer_dimension = 0;
  std::string exclusion_reason;
};

/** 对外发布的单历元定位结果及其可追溯诊断信息。
 * 坐标采用 ECEF；位置、速度和协方差单位分别为 m、m/s、m^2。
 * `clock_bias_m` 与 `isb_m` 以等效距离米表示；optional 为空表示该阶段
 * 没有生成对应量，不能解释为数值零。 */
struct Solution {
  core::GnssTime time;
  SolutionStatus status = SolutionStatus::Invalid;
  std::optional<core::Ecef> position_ecef_m;
  std::optional<core::Ecef> velocity_ecef_m_s;
  std::optional<Eigen::Matrix3d> position_covariance_m2;
  std::optional<core::Ecef> predicted_position_ecef_m;
  // Pre-update covariance, only for the static grouped EKF startup diagnostic.
  std::optional<Eigen::Matrix3d> startup_prediction_covariance_m2;
  std::vector<Reason> reasons;
  FitStatistics fit;
  // FitStatistics 保留滤波器/浮点估计统计；Fixed 解的固定后残差单独记录。
  std::string fit_semantics;
  std::optional<double> fixed_residual_weighted_sse;
  std::optional<int> fixed_residual_rows;
  std::optional<double> base_dt_s;
  std::optional<double> wait_s;
  std::optional<double> clock_bias_m;
  std::optional<double> isb_m;
  std::string estimator;
  std::string state_model;  // epoch_position_wls / static_ekf / velocity_ekf
  std::string used_systems;  // SPP 收敛时实际可观测的星座，逗号分隔
  std::string navigation_policy;
  std::string base_coordinate_id;
  std::optional<core::SatelliteId> reference_satellite;
  std::optional<int> ambiguity_count;
  std::optional<int> state_dimension;
  std::string filter_action;
  std::optional<double> nis;
  std::optional<double> nis_threshold;
  std::vector<std::string> ephemeris_ids;
  std::optional<int> ambiguity_dimension;
  std::optional<double> s1;
  std::optional<double> s2;
  std::optional<double> ratio;
  std::string fix_reason;
  std::string candidate_diagnostics;
  std::optional<std::uint64_t> search_nodes_budget;
  std::optional<std::uint64_t> search_nodes_visited;
  std::string covariance_condition_note;
  std::optional<Eigen::Matrix3d> base_uncertainty_m2;
  std::vector<std::string> ambiguity_identities;
  std::vector<std::int64_t> fixed_integers;
  // 与 fixed_integers 按索引一一对应，仅包含实际被条件化的模糊度。
  std::vector<std::string> fixed_ambiguity_identities;
  std::vector<GroupSolutionDiagnostics> group_diagnostics;
  // SPP 各系统接收机等效钟差，键为 RINEX 系统码。
  std::map<std::string, double> system_clock_biases_m;
};

}  // namespace rtk::estimation
