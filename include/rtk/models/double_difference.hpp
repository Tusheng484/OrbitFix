#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"
#include "rtk/core/signal_id.hpp"
#include "rtk/decode/events.hpp"
#include "rtk/decode/observation.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/models/signal_profile.hpp"

#include <Eigen/Core>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace rtk::estimation {
struct StateLayout;
}

namespace rtk::models {

/// 分组参考卫星映射：标识每个双差分组所选取的基准卫星；键和值的星座必须一致。
using GroupReferences = std::map<models::DdGroupKey, core::SatelliteId>;

/// 每个双差组中允许参与本次观测构造的目标星集合。
/// 空指针表示由状态布局中的全部有效目标星构造；该选择不会重编号状态列。
using GroupTargetSelections =
    std::map<models::DdGroupKey, std::vector<core::SatelliteId>>;

inline constexpr double kGpsLambda1M = kSpeedOfLight / kGpsF1Hz;  // ~0.190294 m
inline constexpr double kGpsLambda2M = kSpeedOfLight / kGpsF2Hz;  // ~0.244210 m

struct StationSignalRow {
  decode::StationId station_id;       // 基站或流动站身份
  decode::SignalMeasurement measurement; // 单星单频观测，原始单位见 decode 定义
  Geometry geometry;                  // 与该测量匹配的发射时刻和接收系几何
  double tgd_s = 0.0;                 // 该信号群延迟，s；不应重复从卫星钟中扣除

  StationSignalRow() = default;
  StationSignalRow(decode::StationId st, decode::SignalMeasurement m, Geometry g, double tgd = 0.0)
      : station_id(std::move(st)), measurement(std::move(m)), geometry(std::move(g)), tgd_s(tgd) {}
};

struct DdRowId {
  DdGroupKey group;             // 行所属双差兼容组
  core::SignalId signal;        // 本行频点信号
  core::SatelliteId target;     // 目标星
  core::SatelliteId reference;  // 参考星
  bool carrier_phase = false;   // false=码，true=载波相位（已换算为米）

  DdRowId(DdGroupKey g, core::SignalId sig, core::SatelliteId tgt,
          core::SatelliteId ref, bool cp = false)
      : group(std::move(g)), signal(sig), target(tgt), reference(ref), carrier_phase(cp) {}

  DdRowId(core::SignalId sig, core::SatelliteId tgt, core::SatelliteId ref, bool cp = false)
      : group(make_group_for_signal(sig)), signal(sig), target(tgt), reference(ref), carrier_phase(cp) {}

 private:
  static DdGroupKey make_group_for_signal(const core::SignalId& sig) {
    if (auto prof = dual_profile(sig.constellation())) {
      return DdGroupKey{sig.constellation(), prof->first, prof->second, "gps_1c"};
    }
    return DdGroupKey{sig.constellation(), sig, sig, "unknown"};
  }
 public:

  bool operator==(const DdRowId& other) const noexcept {
    return group == other.group && signal == other.signal && target == other.target &&
           reference == other.reference && carrier_phase == other.carrier_phase;
  }
  bool operator!=(const DdRowId& other) const noexcept {
    return !(*this == other);
  }
};

struct DdSystem {
  Eigen::VectorXd residual_m;       // 观测减预测的双差残差，m
  Eigen::MatrixXd jacobian;         // 对状态增量的线性化雅可比
  Eigen::MatrixXd covariance_m2;    // 与 rows 同序的全协方差，m²
  std::vector<DdRowId> rows;        // 每一行的可审计身份
  std::vector<std::string> ephemeris_ids; // 参与行构造的星历记录身份
};

struct DoubleDifferenceQualityAssessment {
  bool passed = true;
  DualSignalQualityAssessment base;
  DualSignalQualityAssessment rover;
  std::string failure_detail;
};

/**
 * 联合评估单颗卫星在双站（基站与流动站）双频（4 通道）上的观测质量。
 * 依据 ModelConfig::quality_profile：
 * - Task1Strict：基站与流动站两频点（共 4 观测值）均必须满足高度角 >= elevation_deg 且 C/N0 严格 > minimum_cn0_dbhz 且有限；任一不达标即判定不通过并给出排除原因。
 * - General：任一频点高度角不达标或 C/N0 低于门限/非有限即判定不通过；缺失 C/N0 允许通过（后续做方差降权）。
 */
DoubleDifferenceQualityAssessment assess_double_difference_quality(
    const decode::SignalMeasurement& base_m1,
    const decode::SignalMeasurement& base_m2,
    double base_elevation_rad,
    const decode::SignalMeasurement& rover_m1,
    const decode::SignalMeasurement& rover_m2,
    double rover_elevation_rad,
    const ModelConfig& cfg);

/**
 * 构造多系统分组双差观测方程与全协方差随机模型。
 *
 * 行顺序严格为：按 DdGroupKey 升序，组内按 P_first(d_g)、P_second(d_g)、
 * L_first(d_g)、L_second(d_g)。这里 P 为米制伪距，L 为米制载波相位。
 * 每行对应一个目标卫星相对于该组参考卫星的双差观测。
 * 不足 2 颗有效星或无合格基准星的组明确不贡献行。
 *
 * @param geometry_rows 候选卫星在基站与流动站的双频观测与几何行集合
 * @param layout 状态向量布局（包含显式 groups 与各模糊度的列索引）
 * @param rover_pos 当前流动站位置（作为线性化中心点计算几何距离与 LOS）
 * @param base_pos 基站 ARP 坐标
 * @param candidate_x 可选的当前状态向量（若非空，从中提取各模糊度当前值 a0 用于计算相位预测）
 * @param model_cfg 观测模型配置（高度角/载噪比门限、对流层模型、码/相噪参数）
 * @param refs 每组指定的参考卫星映射
 * @param target_selections 可选的每组目标星子集；状态布局及状态向量保持完整，
 *        仅限制本次输出的双差观测行，避免 PAR 时重编号状态列
 * @return 构造出的 DdSystem（含残差 y、Jacobian H、协方差 R_dd、行身份 rows 与星历 ID）。
 *         无法形成有效组时返回不含该组行的系统；输入契约或协方差不满足要求时抛出异常。
 */
DdSystem build_grouped_double_difference(
    const std::vector<StationSignalRow>& geometry_rows,
    const estimation::StateLayout& layout,
    const core::Ecef& rover_pos,
    const core::Ecef& base_pos,
    const Eigen::VectorXd* candidate_x,
    const ModelConfig& model_cfg,
    const GroupReferences& refs,
    const GroupTargetSelections* target_selections = nullptr);

/**
 * 构造双差观测方程与全协方差随机模型（单组 GPS 兼容包装）。
 *
 * 行顺序严格为：P1(d)、P2(d)、L1(d)、L2(d)，共 4d 行；d 为有效目标星数。
 * 每行对应一个目标卫星相对于参考卫星的双差观测。
 *
 * @param geometry_rows 候选卫星在基站与流动站的双频观测与几何行集合
 * @param layout 状态向量布局（定义各模糊度的列索引与是否动态模式）
 * @param rover_pos 当前流动站位置（作为线性化中心点计算几何距离与 LOS）
 * @param base_pos 基站 ARP 坐标
 * @param candidate_x 可选的当前状态向量（若非空，从中提取各模糊度当前值 a0 用于计算相位预测）
 * @param model_cfg 观测模型配置（高度角/载噪比门限、对流层模型、码/相噪参数）
 * @param reference_sat 显式指定的参考卫星
 * @return 构造出的 DdSystem（含残差 y、Jacobian H、协方差 R_dd、行身份 rows 与星历 ID）
 */
DdSystem build_double_difference(
    const std::vector<StationSignalRow>& geometry_rows,
    const estimation::StateLayout& layout,
    const core::Ecef& rover_pos,
    const core::Ecef& base_pos,
    const Eigen::VectorXd* candidate_x,
    const ModelConfig& model_cfg,
    core::SatelliteId reference_sat);

DdSystem build_double_difference(
    const std::vector<StationSignalRow>& geometry_rows,
    const estimation::StateLayout& layout,
    const core::Ecef& rover_pos,
    const core::Ecef& base_pos,
    const Eigen::VectorXd* candidate_x,
    const ModelConfig& model_cfg);

}  // namespace rtk::models
