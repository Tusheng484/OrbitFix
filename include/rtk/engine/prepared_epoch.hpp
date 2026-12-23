#pragma once

#include "rtk/core/gnss_time.hpp"
#include "rtk/decode/observation.hpp"
#include "rtk/estimation/solution.hpp"
#include "rtk/estimation/spp.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/quality/arc_tracker.hpp"
#include "rtk/sync/epoch_pairer.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::engine {

/**
 * 单站历元准备态（StationPreparation）。
 * 包含单站身份、时间、原始观测引用、独立 SPP 求解结果、站端几何与质量评估。
 */
struct StationPreparation {
  decode::StationId station_id;
  /// 该站观测历元的 GPST 时间。
  core::GnssTime time = core::GnssTime(0, 0);
  /// 原始历元的共享快照；下游只读，避免求解和审计分别复制观测。
  std::shared_ptr<const decode::MeasurementEpoch> raw_epoch;
  estimation::Solution spp_solution;
  std::map<core::SatelliteId, models::Geometry> geometries;
  std::map<core::SatelliteId, models::DualSignalQualityAssessment> quality_assessments;
  std::vector<core::SatelliteId> used_satellites;
  std::vector<core::SatelliteId> rejected_satellites;
  std::map<core::SatelliteId, estimation::Reason> rejection_reasons;
  std::map<core::SatelliteId, estimation::SppSatelliteAudit> spp_satellite_audit;

  /// SPP 估计的接收机钟差，以等效距离米表示。
  [[nodiscard]] std::optional<double> clock_bias_m() const noexcept {
    return spp_solution.clock_bias_m;
  }

  [[nodiscard]] std::optional<double> clock_bias_s() const noexcept {
    if (spp_solution.clock_bias_m.has_value()) {
      return *spp_solution.clock_bias_m / models::kSpeedOfLight;
    }
    return std::nullopt;
  }

  /// 多系统 SPP 估计的系统间偏差，以等效距离米表示。
  [[nodiscard]] std::optional<double> isb_m() const noexcept {
    return spp_solution.isb_m;
  }

  [[nodiscard]] std::optional<double> isb_s() const noexcept {
    if (spp_solution.isb_m.has_value()) {
      return *spp_solution.isb_m / models::kSpeedOfLight;
    }
    return std::nullopt;
  }
};

/**
 * 准备态完备性与诊断状态。
 */
enum class PreparationStatus {
  Complete,           ///< 双站 SPP 均成功且具备足够共视几何
  PartialBaseFailed,  ///< 基准站 SPP 诊断失败，流动站成功
  PartialRoverFailed, ///< 流动站 SPP 失败，基准站成功
  BothFailed          ///< 双站 SPP 均失败
};

inline std::string_view to_string(PreparationStatus status) noexcept {
  switch (status) {
    case PreparationStatus::Complete:
      return "complete";
    case PreparationStatus::PartialBaseFailed:
      return "partial_base_failed";
    case PreparationStatus::PartialRoverFailed:
      return "partial_rover_failed";
    case PreparationStatus::BothFailed:
      return "both_failed";
  }
  return "unknown";
}

/**
 * 双站配对准备态历元快照（PreparedEpoch）。
 * 集中呈现配对时差、双站独立准备态、共视卫星集合、双频码/载波可用集合及星历版本。
 */
struct PreparedEpoch {
  /// 同步器给出的基站/流动站原始历元配对，以及站间时间差。
  sync::EpochPair pair;
  StationPreparation base;
  StationPreparation rover;
  /// rover.time - base.time，单位纳秒。
  std::int64_t rover_minus_base_ns = 0;
  /// 配对器为等候另一站历元累计等待时间，单位纳秒。
  std::uint64_t waited_ns = 0;

  /// 两站均出现且通过基础筛选的卫星。
  std::vector<core::SatelliteId> common_satellites;
  /// 两站共同出现的信号类型。
  std::vector<core::SignalId> common_signals;
  std::map<core::SatelliteId, std::vector<core::SignalId>> common_satellite_signals;

  /// 双站双频测距码均可用且质量达标的卫星
  std::vector<core::SatelliteId> code_available_satellites;

  /// 双站双频载波相位均可用且质量达标的卫星
  std::vector<core::SatelliteId> carrier_available_satellites;

  /// 共视卫星所采用的星历版本/标识
  std::map<core::SatelliteId, std::string> ephemeris_ids;

  PreparationStatus status = PreparationStatus::BothFailed;
  std::vector<estimation::Reason> reasons;

  std::optional<quality::QualityEpoch> base_quality;
  std::optional<quality::QualityEpoch> rover_quality;
};

}  // namespace rtk::engine
