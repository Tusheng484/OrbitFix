#pragma once

#include "rtk/core/coordinates.hpp"
#include "rtk/decode/events.hpp"
#include "rtk/models/receiver_model.hpp"
#include "rtk/ambiguity/fix_options.hpp"
#include "rtk/io/tcp_source.hpp"
#include <nlohmann/json.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::engine {

enum class EstimatorType {
  SppIf,
  SppSingle,
  CodeDd,
  GpsFloatWls,
  GpsFloatEkf
};

inline std::string_view to_string(EstimatorType estimator) noexcept {
  switch (estimator) {
    case EstimatorType::SppIf:
      return "spp_if";
    case EstimatorType::SppSingle:
      return "spp_single";
    case EstimatorType::CodeDd:
      return "code_dd";
    case EstimatorType::GpsFloatWls:
      return "gps_float_wls";
    case EstimatorType::GpsFloatEkf:
      return "gps_float_ekf";
  }
  return "unknown";
}

enum class PositioningMode {
  Static,
  Kinematic
};

enum class DynamicPositionModel {
  Velocity,
  WhiteNoisePosition
};

inline std::string_view to_string(DynamicPositionModel model) noexcept {
  switch (model) {
    case DynamicPositionModel::Velocity:
      return "velocity";
    case DynamicPositionModel::WhiteNoisePosition:
      return "white_noise_position";
  }
  return "unknown";
}

inline std::string_view to_string(PositioningMode mode) noexcept {
  switch (mode) {
    case PositioningMode::Static:
      return "static";
    case PositioningMode::Kinematic:
      return "kinematic";
  }
  return "unknown";
}

enum class NavigationPolicy {
  Postprocess,
  Forward
};

inline std::string_view to_string(NavigationPolicy policy) noexcept {
  switch (policy) {
    case NavigationPolicy::Postprocess:
      return "postprocess";
    case NavigationPolicy::Forward:
      return "forward";
  }
  return "unknown";
}

using models::TroposphereModel;
using models::IonosphereModel;
using models::QualityProfile;
using models::ModelConfig;
using models::to_string;

enum class InputFormat {
  Rinex3,
  NovatelOemBinary
};

inline std::string_view to_string(InputFormat fmt) noexcept {
  switch (fmt) {
    case InputFormat::Rinex3:
      return "rinex3";
    case InputFormat::NovatelOemBinary:
      return "novatel_oem_binary";
  }
  return "unknown";
}

enum class DataKind {
  Synthetic,
  OfficialReencoded,
  RealOem,
  RealRinex,
  Unknown
};

inline std::string_view to_string(DataKind kind) noexcept {
  switch (kind) {
    case DataKind::Synthetic:
      return "synthetic";
    case DataKind::OfficialReencoded:
      return "official_reencoded";
    case DataKind::RealOem:
      return "real_oem";
    case DataKind::RealRinex:
      return "real_rinex";
    case DataKind::Unknown:
      return "unknown";
  }
  return "unknown";
}

DataKind infer_data_kind(const std::string& path, InputFormat format = InputFormat::Rinex3) noexcept;

/// 单站输入文件及其可选近似坐标；approximate_xyz_m 单位为 ECEF 米。
struct StationInputConfig {
  InputFormat format = InputFormat::Rinex3;
  std::string path;
  std::string station_id;
  std::optional<core::Ecef> approximate_xyz_m;
  std::optional<DataKind> data_kind;
  std::optional<io::TcpClientConfig> tcp = std::nullopt;

  operator const std::string&() const noexcept { return path; }
  bool operator==(const std::string& other) const noexcept { return path == other; }
  bool operator==(const char* other) const noexcept { return path == other; }
  bool empty() const noexcept { return path.empty() && !tcp; }
};

/// 两站输入、导航文件和 OEM 分块读取上限。
struct InputConfig {
  StationInputConfig rover;
  std::optional<StationInputConfig> base;
  std::vector<std::string> navigation;
  std::optional<std::string> bds_orbit_catalog;
  std::size_t oem_block_size = 4096;
};

/// 历元配对的时间容差、最长等待和缓存上限；时间字段分别以秒/纳秒为单位。
struct SyncConfig {
  double tolerance_s = 0.0001;
  std::uint64_t tolerance_ns = 100000;
  double wait_timeout_s = 2.0;
  double max_age_s = 30.0;
  std::size_t max_epochs = 1000;
};

struct PreparationOutputConfig {
  bool enabled = false;
  std::string schema_version = "1.0.0";
  std::optional<std::string> base_observations_file;
  std::optional<std::string> rover_observations_file;
  std::optional<std::string> prepared_epochs_file;
  std::optional<std::string> summary_file;
  bool overwrite = false;
  std::vector<std::int64_t> matrix_audit_gpst_seconds;
  std::vector<std::string> matrix_audit_satellites;
};

/// 解输出格式及准备态输出配置。
struct OutputConfig {
  std::string solution_file;
  bool overwrite = false;
  std::string format = "csv";
  std::optional<std::string> summary_file;
  PreparationOutputConfig preparation;
  bool console_output = true;
};

/// 基站原始坐标描述及换算后的 ARP ECEF 坐标（米）。
struct BaseStationConfig {
  decode::BaseStationInfo info;
  core::Ecef arp_ecef_m;
  std::string coordinate_id;
};

struct AmbiguityConfig {
  bool enabled = false;
  rtk::ambiguity::FixOptions options;
  bool hold = false;
};

/// 仅控制独立 SPP 的 BDS GEO 观测；不改变双差候选星或参考星集合。
struct SppConfig {
  bool exclude_bds_geo = false;
  double single_iono_sigma_m = 10.0;  // 单频未改正电离层的先验标准差，m
};

/// 经严格 schema 校验后的求解配置；config_digest 用于输出审计和复现。
struct SolveConfig {
  std::uint32_t schema_version = 1;
  EstimatorType estimator = EstimatorType::SppIf;
  PositioningMode mode = PositioningMode::Static;
  DynamicPositionModel dynamic_position_model = DynamicPositionModel::Velocity;
  double process_noise_accel_m2_s3 = 1.0;
  double position_process_noise_m2_per_s = 0.0;
  double ambiguity_process_noise_cycles2_per_s = 0.0;
  double sample_interval_s = 0.0;
  double reset_gap_s = 5.0;
  std::optional<double> initialization_max_code_rms_m;
  std::optional<double> initialization_max_phase_rms_m;
  NavigationPolicy navigation_policy = NavigationPolicy::Postprocess;
  InputConfig input;
  SyncConfig sync;
  ModelConfig model;
  SppConfig spp;
  std::optional<BaseStationConfig> base_station;
  OutputConfig output;
  AmbiguityConfig ambiguity;
  std::string residual_atmosphere = "short_residual";
  double ionosphere_prior_sigma_m = 1.0;
  double ionosphere_rw_m2_per_s = 1e-4;
  std::optional<std::string> receiver_pair_class;
  std::vector<std::string> systems = {"G"};
  std::string config_digest;
  double max_duration_s = 0.0;  // TCP only; zero runs until explicitly stopped.

  [[nodiscard]] std::string effective_receiver_pair_class() const noexcept;

  [[nodiscard]] bool uses_grouped_solver() const noexcept {
    return supports_constellation(core::Constellation::BeiDou) ||
           supports_constellation(core::Constellation::Galileo);
  }

  [[nodiscard]] bool supports_constellation(core::Constellation c) const noexcept {
    for (const auto& s : systems) {
      if (s.size() == 1 && s.front() == core::constellation_code(c)) return true;
    }
    return false;
  }
};

/** 将基站坐标信息根据参考基准（Monument 或 ARP）转换为 Antenna Reference Point (ARP) 的 ECEF 坐标。
 * Monument 时利用当地 ENU 旋转矩阵将 (Height, East, North) 偏心转换到 ECEF。
 */
core::Ecef compute_base_arp_ecef(const decode::BaseStationInfo& info);

/** 解析并严格校验定位配置 JSON。
 * 若提供 config_dir，input 和 output 中的相对路径将基于 config_dir 解析。
 * 出现未知字段、非法参数范围、缺失必要字段或站坐标冲突时抛出 std::invalid_argument。
 */
SolveConfig parse_solve_config(const nlohmann::json& json_data,
                               const std::filesystem::path& config_dir = {});

/**
 * 校验输入、配置与输出文件路径是否存在别名或互相覆盖冲突。
 * 检查项包括：
 * 1. 任何输出路径不能指向任一输入文件或配置文件；
 * 2. 任何两个输出路径不能指向同一目标文件；
 * 3. 跨平台支持大小写无关（Windows）与规范化绝对路径比较。
 * 若发现冲突，抛出 std::invalid_argument。
 */
void validate_io_paths(const SolveConfig& config,
                       const std::filesystem::path& config_path = {});

}  // namespace rtk::engine
