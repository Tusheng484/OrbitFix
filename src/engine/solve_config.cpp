#include "rtk/engine/solve_config.hpp"
#include "rtk/models/signal_profile.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace rtk::engine {
namespace {

void check_unknown_keys(const nlohmann::json& obj,
                        const std::unordered_set<std::string>& allowed,
                        const std::string& section) {
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    if (allowed.find(it.key()) == allowed.end()) {
      throw std::invalid_argument("Unknown field '" + it.key() + "' in " + section);
    }
  }
}

std::string resolve_path(const std::string& p, const std::filesystem::path& base_dir) {
  if (p.empty() || base_dir.empty()) {
    return p;
  }
  const std::filesystem::path path(p);
  if (path.is_relative()) {
    return (base_dir / path).lexically_normal().generic_string();
  }
  return path.lexically_normal().generic_string();
}

bool has_suffix(const std::string& str, const std::string& suffix) noexcept {
  return str.size() >= suffix.size() &&
         str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
}

}  // namespace

DataKind infer_data_kind(const std::string& path, InputFormat format) noexcept {
  std::string lower = path;
  for (auto& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));

  if (lower.find("synthetic") != std::string::npos || lower.find("synth") != std::string::npos) {
    return DataKind::Synthetic;
  }
  if (lower.find("official-reencoded") != std::string::npos ||
      lower.find("official_reencoded") != std::string::npos ||
      lower.find("gpsephem-official") != std::string::npos) {
    return DataKind::OfficialReencoded;
  }
  if (lower.find("oem7") != std::string::npos ||
      has_suffix(lower, ".gps") || has_suffix(lower, ".bin") || has_suffix(lower, ".oem")) {
    return DataKind::RealOem;
  }
  if (has_suffix(lower, ".rnx") || has_suffix(lower, ".obs") ||
      has_suffix(lower, ".24o") || has_suffix(lower, ".25o") || lower.find("wettzell") != std::string::npos) {
    return DataKind::RealRinex;
  }
  if (format == InputFormat::NovatelOemBinary) {
    return DataKind::RealOem;
  }
  return DataKind::Unknown;
}

namespace {

StationInputConfig parse_station_input(
    const nlohmann::json& j,
    const std::string& field_name,
    decode::StationRole default_role,
    const std::filesystem::path& config_dir) {
  StationInputConfig cfg;
  if (j.is_string()) {
    const std::string s = j.get<std::string>();
    if (s.empty()) {
      throw std::invalid_argument(field_name + " path must be non-empty");
    }
    cfg.format = InputFormat::Rinex3;
    cfg.path = resolve_path(s, config_dir);
    cfg.station_id = (default_role == decode::StationRole::Rover ? "rover" : "base");
    cfg.data_kind = infer_data_kind(s, cfg.format);
    return cfg;
  }
  if (!j.is_object()) {
    throw std::invalid_argument(field_name + " must be a string or JSON object");
  }
  check_unknown_keys(j, {"format", "path", "tcp", "station_id", "approximate_xyz_m", "data_kind"}, field_name);
  if (j.contains("tcp")) {
    if (j.contains("path") || !j["tcp"].is_object()) {
      throw std::invalid_argument(field_name + ".tcp requires an object and excludes path");
    }
    const auto& t = j["tcp"];
    check_unknown_keys(t, {"host", "port", "connect_timeout_ms", "read_timeout_ms", "max_retries",
                          "retry_backoff_base_s", "max_queue_bytes", "idle_timeout_ms"}, field_name + ".tcp");
    io::TcpClientConfig tcp;
    if (!t.contains("host") || !t["host"].is_string() ||
        !io::is_numeric_tcp_host(t["host"].get<std::string>())) {
      throw std::invalid_argument(field_name + ".tcp.host must be a numeric IPv4/IPv6 address or localhost");
    }
    tcp.host = t["host"].get<std::string>();
    const auto integer = [&](const char* key, std::uint64_t fallback, std::uint64_t low, std::uint64_t high) {
      if (!t.contains(key)) return fallback;
      const auto& value = t[key];
      if (!value.is_number_integer() || value.get<double>() < static_cast<double>(low) ||
          value.get<double>() > static_cast<double>(high)) {
        throw std::invalid_argument(field_name + ".tcp." + key + " is outside its integer range");
      }
      return value.get<std::uint64_t>();
    };
    tcp.port = static_cast<std::uint16_t>(integer("port", 0, 1, 65535));
    if (!tcp.port) throw std::invalid_argument(field_name + ".tcp.port is required");
    tcp.connect_timeout_ms = static_cast<std::uint32_t>(integer("connect_timeout_ms", 5000, 1, 60000));
    tcp.read_timeout_ms = static_cast<std::uint32_t>(integer("read_timeout_ms", 100, 1, 1000));
    tcp.idle_timeout_ms = static_cast<std::uint32_t>(integer("idle_timeout_ms", 15000, 1, 3600000));
    tcp.max_retries = static_cast<std::uint32_t>(integer("max_retries", 10, 0, 1000000));
    tcp.max_queue_bytes = static_cast<std::size_t>(integer("max_queue_bytes", 8388608, 1, 67108864));
    if (t.contains("retry_backoff_base_s")) {
      if (!t["retry_backoff_base_s"].is_number()) throw std::invalid_argument("TCP retry backoff must be numeric");
      tcp.retry_backoff_base_s = t["retry_backoff_base_s"].get<double>();
      if (!std::isfinite(tcp.retry_backoff_base_s) || tcp.retry_backoff_base_s <= 0 || tcp.retry_backoff_base_s > 60) {
        throw std::invalid_argument("TCP retry backoff must be in (0, 60] seconds");
      }
    }
    cfg.tcp = tcp;
  } else if (!j.contains("path") || !j["path"].is_string() || j["path"].get<std::string>().empty()) {
    throw std::invalid_argument(field_name + ".path is required and must be a non-empty string");
  } else {
    cfg.path = resolve_path(j["path"].get<std::string>(), config_dir);
  }

  if (j.contains("format")) {
    if (!j["format"].is_string()) {
      throw std::invalid_argument(field_name + ".format must be a string");
    }
    const std::string fmt = j["format"].get<std::string>();
    if (fmt == "rinex3") {
      cfg.format = InputFormat::Rinex3;
    } else if (fmt == "novatel_oem_binary") {
      cfg.format = InputFormat::NovatelOemBinary;
    } else {
      throw std::invalid_argument("Unsupported " + field_name + ".format '" + fmt +
                                  "'; supported: 'rinex3', 'novatel_oem_binary'");
    }
  } else {
    cfg.format = InputFormat::Rinex3;
  }

  if (cfg.tcp && cfg.format != InputFormat::NovatelOemBinary) {
    throw std::invalid_argument(field_name + ".tcp requires format novatel_oem_binary");
  }
  if (j.contains("station_id")) {
    if (!j["station_id"].is_string() || j["station_id"].get<std::string>().empty()) {
      throw std::invalid_argument(field_name + ".station_id must be a non-empty string");
    }
    cfg.station_id = j["station_id"].get<std::string>();
  } else {
    cfg.station_id = (default_role == decode::StationRole::Rover ? "rover" : "base");
  }

  if (j.contains("approximate_xyz_m")) {
    if (!j["approximate_xyz_m"].is_array() || j["approximate_xyz_m"].size() != 3) {
      throw std::invalid_argument(field_name + ".approximate_xyz_m must be a 3-element numeric array");
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (!j["approximate_xyz_m"][i].is_number()) {
        throw std::invalid_argument(field_name + ".approximate_xyz_m elements must be numbers");
      }
    }
    const double x = j["approximate_xyz_m"][0].get<double>();
    const double y = j["approximate_xyz_m"][1].get<double>();
    const double z = j["approximate_xyz_m"][2].get<double>();
    core::Ecef ecef(x, y, z);
    if (!ecef.allFinite() || ecef.norm() < 1000.0) {
      throw std::invalid_argument(field_name + ".approximate_xyz_m must be finite and plausible (>1000m)");
    }
    cfg.approximate_xyz_m = ecef;
  }

  if (j.contains("data_kind")) {
    if (!j["data_kind"].is_string()) {
      throw std::invalid_argument(field_name + ".data_kind must be a string");
    }
    const std::string dk = j["data_kind"].get<std::string>();
    if (dk == "synthetic") {
      cfg.data_kind = DataKind::Synthetic;
    } else if (dk == "official_reencoded") {
      cfg.data_kind = DataKind::OfficialReencoded;
    } else if (dk == "real_oem") {
      cfg.data_kind = DataKind::RealOem;
    } else if (dk == "real_rinex") {
      cfg.data_kind = DataKind::RealRinex;
    } else if (dk == "unknown") {
      cfg.data_kind = DataKind::Unknown;
    } else {
      throw std::invalid_argument("Unsupported " + field_name + ".data_kind '" + dk +
                                  "'; supported: synthetic, official_reencoded, real_oem, real_rinex, unknown");
    }
  } else {
    cfg.data_kind = cfg.tcp ? DataKind::Unknown : infer_data_kind(cfg.path, cfg.format);
  }
  return cfg;
}

}  // namespace

core::Ecef compute_base_arp_ecef(const decode::BaseStationInfo& info) {
  // Monument 坐标先视为标志点 ECEF，再用当地椭球 Up/East/North 旋转偏心向量；
  // ARP 坐标直接返回，避免对已是天线参考点的坐标重复应用偏心。
  decode::validate_station_info(info);
  const core::Ecef marker(info.ecef_m[0], info.ecef_m[1], info.ecef_m[2]);

  if (info.reference == decode::CoordinateReference::AntennaReferencePoint) {
    return marker;
  }

  if (info.reference == decode::CoordinateReference::Monument) {
    // antenna_hen_m 约定：[0] = Height (Up), [1] = East, [2] = North (米)
    const double height = info.antenna_hen_m[0];
    const double east = info.antenna_hen_m[1];
    const double north = info.antenna_hen_m[2];

    const Eigen::Matrix3d r_ecef_to_enu = core::ecef_to_enu_rotation(marker);
    const core::Enu enu_offset(east, north, height);
    const core::Ecef ecef_offset = r_ecef_to_enu.transpose() * enu_offset;
    return marker + ecef_offset;
  }

  throw std::invalid_argument("Unknown base station coordinate reference");
}

SolveConfig parse_solve_config(const nlohmann::json& json_data,
                               const std::filesystem::path& config_dir) {
  // 解析采用“拒绝未知字段 + 字段级范围校验 + 跨字段约束”的顺序，
  // 使配置错误在打开输入或输出文件前暴露。
  if (!json_data.is_object()) {
    throw std::invalid_argument("Configuration root must be a JSON object");
  }

  const std::unordered_set<std::string> root_allowed = {
      "schema_version", "estimator", "mode", "sample_interval_s", "reset_gap_s",
      "filter", "navigation_policy", "input", "sync", "model", "base_station", "output", "realtime",
      "ambiguity", "residual_atmosphere", "ionosphere_prior_sigma_m", "ionosphere_rw_m2_per_s", "systems",
      "quality_profile", "receiver_pair_class", "spp", "prediction"
  };
  check_unknown_keys(json_data, root_allowed, "root configuration");

  SolveConfig cfg;
  if (json_data.contains("spp")) {
    const auto& spp_j = json_data["spp"];
    if (!spp_j.is_object()) {
      throw std::invalid_argument("spp section must be an object");
    }
    check_unknown_keys(spp_j, {"exclude_bds_geo", "single_iono_sigma_m"}, "spp section");
    if (spp_j.contains("exclude_bds_geo")) {
      if (!spp_j["exclude_bds_geo"].is_boolean()) {
        throw std::invalid_argument("spp.exclude_bds_geo must be a boolean");
      }
      cfg.spp.exclude_bds_geo = spp_j["exclude_bds_geo"].get<bool>();
    }
    if (spp_j.contains("single_iono_sigma_m")) {
      if (!spp_j["single_iono_sigma_m"].is_number()) {
        throw std::invalid_argument("spp.single_iono_sigma_m must be a number");
      }
      const double sigma = spp_j["single_iono_sigma_m"].get<double>();
      if (!std::isfinite(sigma) || sigma <= 0.0) {
        throw std::invalid_argument("spp.single_iono_sigma_m must be positive and finite");
      }
      cfg.spp.single_iono_sigma_m = sigma;
    }
  }

  // 1. schema_version
  if (!json_data.contains("schema_version") ||
      !json_data["schema_version"].is_number_integer()) {
    throw std::invalid_argument("Missing or invalid schema_version (expected integer 1)");
  }
  cfg.schema_version = json_data["schema_version"].get<std::uint32_t>();
  if (cfg.schema_version != 1) {
    throw std::invalid_argument("Unsupported schema_version: " +
                                std::to_string(cfg.schema_version) + " (expected 1)");
  }

  // 2. estimator
  if (!json_data.contains("estimator") || !json_data["estimator"].is_string()) {
    throw std::invalid_argument("Missing or invalid estimator in configuration");
  }
  const std::string est_str = json_data["estimator"].get<std::string>();
  if (est_str == "spp_if") {
    cfg.estimator = EstimatorType::SppIf;
  } else if (est_str == "spp_single") {
    cfg.estimator = EstimatorType::SppSingle;
  } else if (est_str == "code_dd") {
    cfg.estimator = EstimatorType::CodeDd;
  } else if (est_str == "gps_float_wls") {
    cfg.estimator = EstimatorType::GpsFloatWls;
  } else if (est_str == "gps_float_ekf") {
    cfg.estimator = EstimatorType::GpsFloatEkf;
  } else {
    throw std::invalid_argument("Unsupported estimator '" + est_str +
                                "'; supported: spp_if, spp_single, code_dd, gps_float_wls, gps_float_ekf");
  }

  // 3. mode (optional, default: static)
  if (json_data.contains("mode")) {
    if (!json_data["mode"].is_string()) {
      throw std::invalid_argument("Invalid mode in configuration (expected string)");
    }
    const std::string mode_str = json_data["mode"].get<std::string>();
    if (mode_str == "static") {
      cfg.mode = PositioningMode::Static;
    } else if (mode_str == "kinematic") {
      cfg.mode = PositioningMode::Kinematic;
    } else {
      throw std::invalid_argument("Unsupported mode '" + mode_str +
                                  "'; supported: static, kinematic");
    }
  } else {
    cfg.mode = PositioningMode::Static;
  }

  // 4. sample_interval_s (mandatory, finite, > 0)
  if (!json_data.contains("sample_interval_s") ||
      !json_data["sample_interval_s"].is_number()) {
    throw std::invalid_argument("Missing or invalid sample_interval_s in configuration");
  }
  cfg.sample_interval_s = json_data["sample_interval_s"].get<double>();
  if (!std::isfinite(cfg.sample_interval_s) || cfg.sample_interval_s <= 0.0) {
    throw std::invalid_argument("sample_interval_s must be finite and > 0");
  }

  // 4b. reset_gap_s (optional, in root or filter section)
  bool has_explicit_reset_gap = false;
  if (json_data.contains("reset_gap_s")) {
    if (!json_data["reset_gap_s"].is_number()) {
      throw std::invalid_argument("reset_gap_s must be a number");
    }
    cfg.reset_gap_s = json_data["reset_gap_s"].get<double>();
    has_explicit_reset_gap = true;
  }
  if (json_data.contains("filter")) {
    if (!json_data["filter"].is_object()) {
      throw std::invalid_argument("filter section must be a JSON object");
    }
    const auto& filter_j = json_data["filter"];
    check_unknown_keys(filter_j, {"reset_gap_s", "initialization_max_code_rms_m",
                                  "initialization_max_phase_rms_m"}, "filter section");
    if (filter_j.contains("reset_gap_s")) {
      if (!filter_j["reset_gap_s"].is_number()) {
        throw std::invalid_argument("filter.reset_gap_s must be a number");
      }
      cfg.reset_gap_s = filter_j["reset_gap_s"].get<double>();
      has_explicit_reset_gap = true;
    }
    for (const auto& [name, target] : {
             std::pair<const char*, std::optional<double>*>{
                 "initialization_max_code_rms_m", &cfg.initialization_max_code_rms_m},
             {"initialization_max_phase_rms_m", &cfg.initialization_max_phase_rms_m}}) {
      if (!filter_j.contains(name)) continue;
      if (!filter_j[name].is_number()) {
        throw std::invalid_argument(std::string("filter.") + name + " must be a number");
      }
      const double value = filter_j[name].get<double>();
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string("filter.") + name + " must be positive and finite");
      }
      *target = value;
    }
  }
  if (!has_explicit_reset_gap) {
    cfg.reset_gap_s = std::max(5.0, 2.0 * cfg.sample_interval_s);
  }
  if (!std::isfinite(cfg.reset_gap_s) || cfg.reset_gap_s <= 0.0) {
    throw std::invalid_argument("reset_gap_s must be positive and finite");
  }

  if (json_data.contains("prediction")) {
    const auto& prediction_j = json_data["prediction"];
    if (!prediction_j.is_object()) {
      throw std::invalid_argument("prediction section must be an object");
    }
    check_unknown_keys(prediction_j,
        {"dynamic_position_model", "process_noise_accel_m2_s3",
         "position_process_noise_m2_per_s", "ambiguity_process_noise_cycles2_per_s"},
        "prediction section");
    if (prediction_j.contains("dynamic_position_model")) {
      if (!prediction_j["dynamic_position_model"].is_string()) {
        throw std::invalid_argument("prediction.dynamic_position_model must be a string");
      }
      const auto model = prediction_j["dynamic_position_model"].get<std::string>();
      if (model == "velocity") {
        cfg.dynamic_position_model = DynamicPositionModel::Velocity;
      } else if (model == "white_noise_position") {
        cfg.dynamic_position_model = DynamicPositionModel::WhiteNoisePosition;
      } else {
        throw std::invalid_argument(
            "prediction.dynamic_position_model must be 'velocity' or 'white_noise_position'");
      }
    }
    for (const auto& [name, target] : {
             std::pair<const char*, double*>{"process_noise_accel_m2_s3", &cfg.process_noise_accel_m2_s3},
             {"position_process_noise_m2_per_s", &cfg.position_process_noise_m2_per_s},
             {"ambiguity_process_noise_cycles2_per_s", &cfg.ambiguity_process_noise_cycles2_per_s}}) {
      if (!prediction_j.contains(name)) continue;
      if (!prediction_j[name].is_number()) {
        throw std::invalid_argument(std::string("prediction.") + name + " must be a number");
      }
      const double value = prediction_j[name].get<double>();
      if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string("prediction.") + name + " must be non-negative and finite");
      }
      *target = value;
    }
  }
  if (cfg.mode != PositioningMode::Kinematic &&
      cfg.dynamic_position_model != DynamicPositionModel::Velocity) {
    throw std::invalid_argument(
        "prediction.dynamic_position_model='white_noise_position' requires mode='kinematic'");
  }
  if (cfg.reset_gap_s < 1.5 * cfg.sample_interval_s) {
    throw std::invalid_argument("reset_gap_s (" + std::to_string(cfg.reset_gap_s) +
                                ") must be >= 1.5 * sample_interval_s (" +
                                std::to_string(1.5 * cfg.sample_interval_s) + ")");
  }

  // 5. navigation_policy (optional, default: postprocess)
  if (json_data.contains("navigation_policy")) {
    if (!json_data["navigation_policy"].is_string()) {
      throw std::invalid_argument("Invalid navigation_policy in configuration");
    }
    const std::string pol_str = json_data["navigation_policy"].get<std::string>();
    if (pol_str == "postprocess") {
      cfg.navigation_policy = NavigationPolicy::Postprocess;
    } else if (pol_str == "forward") {
      cfg.navigation_policy = NavigationPolicy::Forward;
    } else {
      throw std::invalid_argument("Unsupported navigation_policy '" + pol_str +
                                  "'; supported: postprocess");
    }
  } else {
    cfg.navigation_policy = NavigationPolicy::Postprocess;
  }

  // 6. input section
  if (!json_data.contains("input") || !json_data["input"].is_object()) {
    throw std::invalid_argument("Missing or invalid input section in configuration");
  }
  const auto& input_j = json_data["input"];
  check_unknown_keys(input_j, {"rover", "base", "navigation", "bds_orbit_catalog", "oem_block_size"}, "input section");

  if (!input_j.contains("rover")) {
    throw std::invalid_argument("input.rover is required");
  }
  cfg.input.rover = parse_station_input(input_j["rover"], "input.rover", decode::StationRole::Rover, config_dir);

  if (input_j.contains("base")) {
    cfg.input.base = parse_station_input(input_j["base"], "input.base", decode::StationRole::Base, config_dir);
  }

  const bool realtime = cfg.input.rover.tcp.has_value();
  if (cfg.input.base && cfg.input.base->tcp.has_value() != realtime) {
    throw std::invalid_argument("TCP and file station inputs cannot be mixed");
  }
  if (realtime) {
    if (json_data.contains("navigation_policy") && cfg.navigation_policy != NavigationPolicy::Forward) {
      throw std::invalid_argument("TCP input requires navigation_policy forward");
    }
    cfg.navigation_policy = NavigationPolicy::Forward;
  } else if (cfg.navigation_policy == NavigationPolicy::Forward) {
    throw std::invalid_argument("navigation_policy 'forward' is not supported for file-based configuration without streaming arrival event semantics");
  }
  if (json_data.contains("realtime")) {
    const auto& rt = json_data["realtime"];
    if (!realtime || !rt.is_object()) throw std::invalid_argument("realtime requires TCP input and an object");
    check_unknown_keys(rt, {"max_duration_s"}, "realtime");
    if (rt.contains("max_duration_s")) {
      if (!rt["max_duration_s"].is_number()) throw std::invalid_argument("realtime.max_duration_s must be numeric");
      cfg.max_duration_s = rt["max_duration_s"].get<double>();
      if (!std::isfinite(cfg.max_duration_s) || cfg.max_duration_s < 0 || cfg.max_duration_s > 31536000) {
        throw std::invalid_argument("realtime.max_duration_s must be in [0, 31536000]");
      }
    }
  }

  if ((cfg.estimator == EstimatorType::CodeDd ||
       cfg.estimator == EstimatorType::GpsFloatWls ||
       cfg.estimator == EstimatorType::GpsFloatEkf) && !cfg.input.base.has_value()) {
    throw std::invalid_argument("Estimator '" + std::string(to_string(cfg.estimator)) +
                                "' requires input.base to be specified");
  }

  const bool all_oem = (cfg.input.rover.format == InputFormat::NovatelOemBinary) &&
                       (!cfg.input.base.has_value() || cfg.input.base->format == InputFormat::NovatelOemBinary);

  if (input_j.contains("navigation")) {
    if (!input_j["navigation"].is_array() || input_j["navigation"].empty()) {
      throw std::invalid_argument("input.navigation must be a non-empty array of file paths");
    }
    for (const auto& nav_item : input_j["navigation"]) {
      if (!nav_item.is_string() || nav_item.get<std::string>().empty()) {
        throw std::invalid_argument("input.navigation elements must be non-empty strings");
      }
      cfg.input.navigation.push_back(
          resolve_path(nav_item.get<std::string>(), config_dir));
    }
  } else if (!all_oem) {
    throw std::invalid_argument("input.navigation must be a non-empty array of file paths");
  }

  if (input_j.contains("bds_orbit_catalog")) {
    if (!input_j["bds_orbit_catalog"].is_string() || input_j["bds_orbit_catalog"].get<std::string>().empty()) {
      throw std::invalid_argument("input.bds_orbit_catalog must be a non-empty string");
    }
    cfg.input.bds_orbit_catalog = resolve_path(input_j["bds_orbit_catalog"].get<std::string>(), config_dir);
  }

  if (input_j.contains("oem_block_size")) {
    if (!input_j["oem_block_size"].is_number_integer() || input_j["oem_block_size"].get<std::int64_t>() <= 0) {
      throw std::invalid_argument("input.oem_block_size must be a positive integer");
    }
    cfg.input.oem_block_size = static_cast<std::size_t>(input_j["oem_block_size"].get<std::int64_t>());
  }

  // 7. sync section
  if (json_data.contains("sync")) {
    if (!json_data["sync"].is_object()) {
      throw std::invalid_argument("sync section must be a JSON object");
    }
    const auto& sync_j = json_data["sync"];
    check_unknown_keys(sync_j, {"tolerance_s", "tolerance_ns", "wait_timeout_s", "max_age_s", "max_epochs"},
                       "sync section");

    if (sync_j.contains("tolerance_ns")) {
      if (!sync_j["tolerance_ns"].is_number_integer()) {
        throw std::invalid_argument("sync.tolerance_ns must be an integer");
      }
      const auto tol_ns = sync_j["tolerance_ns"].get<std::int64_t>();
      if (tol_ns < 0 || tol_ns >= 1'000'000LL) {
        throw std::invalid_argument("sync.tolerance_ns must be in range [0, 1000000) nanoseconds (< 1 ms)");
      }
      cfg.sync.tolerance_ns = static_cast<std::uint64_t>(tol_ns);
      cfg.sync.tolerance_s = static_cast<double>(tol_ns) * 1.0e-9;
    }

    if (sync_j.contains("tolerance_s")) {
      if (!sync_j["tolerance_s"].is_number()) {
        throw std::invalid_argument("sync.tolerance_s must be a number");
      }
      const double tol = sync_j["tolerance_s"].get<double>();
      if (!std::isfinite(tol) || tol < 0.0) {
        throw std::invalid_argument("sync.tolerance_s must be non-negative and finite");
      }
      const auto tol_ns = static_cast<std::uint64_t>(std::llround(tol * 1.0e9));
      if (tol_ns >= 1'000'000ULL) {
        throw std::invalid_argument("sync.tolerance_s must convert to strictly less than 1,000,000 ns (< 0.001 s)");
      }
      if (sync_j.contains("tolerance_ns") && cfg.sync.tolerance_ns != tol_ns) {
        throw std::invalid_argument("sync.tolerance_s and sync.tolerance_ns conflict");
      }
      cfg.sync.tolerance_s = tol;
      cfg.sync.tolerance_ns = tol_ns;
    }

    if (sync_j.contains("wait_timeout_s")) {
      if (!sync_j["wait_timeout_s"].is_number()) {
        throw std::invalid_argument("sync.wait_timeout_s must be a number");
      }
      const double wt = sync_j["wait_timeout_s"].get<double>();
      if (!std::isfinite(wt) || wt <= 0.0) {
        throw std::invalid_argument("sync.wait_timeout_s must be positive and finite");
      }
      cfg.sync.wait_timeout_s = wt;
    }

    if (sync_j.contains("max_age_s")) {
      if (!sync_j["max_age_s"].is_number()) {
        throw std::invalid_argument("sync.max_age_s must be a number");
      }
      const double ma = sync_j["max_age_s"].get<double>();
      if (!std::isfinite(ma) || ma <= 0.0) {
        throw std::invalid_argument("sync.max_age_s must be positive and finite");
      }
      cfg.sync.max_age_s = ma;
    }

    if (cfg.sync.max_age_s < cfg.sync.wait_timeout_s) {
      throw std::invalid_argument("sync.max_age_s must be >= sync.wait_timeout_s");
    }

    if (sync_j.contains("max_epochs")) {
      if (!sync_j["max_epochs"].is_number_integer()) {
        throw std::invalid_argument("sync.max_epochs must be a positive integer");
      }
      const auto me = sync_j["max_epochs"].get<std::int64_t>();
      if (me <= 0) {
        throw std::invalid_argument("sync.max_epochs must be > 0");
      }
      cfg.sync.max_epochs = static_cast<std::size_t>(me);
    }
  }

  // 8. model section
  if (json_data.contains("model")) {
    if (!json_data["model"].is_object()) {
      throw std::invalid_argument("model section must be a JSON object");
    }
    const auto& model_j = json_data["model"];
    check_unknown_keys(model_j,
                       {"quality_profile", "elevation_deg", "minimum_cn0_dbhz", "code_a_m", "code_b_m",
                        "phase_a_m", "phase_b_m", "troposphere", "ionosphere", "residual_atmosphere"},
                       "model section");

    if (model_j.contains("quality_profile")) {
      if (!model_j["quality_profile"].is_string()) {
        throw std::invalid_argument("model.quality_profile must be a string");
      }
      const std::string qp = model_j["quality_profile"].get<std::string>();
      if (qp == "general") {
        cfg.model.quality_profile = models::QualityProfile::General;
      } else if (qp == "task1_strict") {
        cfg.model.quality_profile = models::QualityProfile::Task1Strict;
      } else {
        throw std::invalid_argument("model.quality_profile must be 'general' or 'task1_strict'");
      }
    }

    if (model_j.contains("elevation_deg")) {
      if (!model_j["elevation_deg"].is_number()) {
        throw std::invalid_argument("model.elevation_deg must be a number");
      }
      const double el = model_j["elevation_deg"].get<double>();
      if (!std::isfinite(el) || el < 0.0 || el > 90.0) {
        throw std::invalid_argument("model.elevation_deg must be in [0, 90]");
      }
      cfg.model.elevation_deg = el;
    }

    if (model_j.contains("minimum_cn0_dbhz")) {
      if (!model_j["minimum_cn0_dbhz"].is_number()) {
        throw std::invalid_argument("model.minimum_cn0_dbhz must be a number");
      }
      const double cn0 = model_j["minimum_cn0_dbhz"].get<double>();
      if (!std::isfinite(cn0) || cn0 < 0.0) {
        throw std::invalid_argument("model.minimum_cn0_dbhz must be non-negative");
      }
      cfg.model.minimum_cn0_dbhz = cn0;
    }

    if (model_j.contains("code_a_m")) {
      if (!model_j["code_a_m"].is_number()) {
        throw std::invalid_argument("model.code_a_m must be a number");
      }
      const double a = model_j["code_a_m"].get<double>();
      if (!std::isfinite(a) || a <= 0.0) {
        throw std::invalid_argument("model.code_a_m must be positive and finite");
      }
      cfg.model.code_a_m = a;
    }

    if (model_j.contains("code_b_m")) {
      if (!model_j["code_b_m"].is_number()) {
        throw std::invalid_argument("model.code_b_m must be a number");
      }
      const double b = model_j["code_b_m"].get<double>();
      if (!std::isfinite(b) || b < 0.0) {
        throw std::invalid_argument("model.code_b_m must be non-negative and finite");
      }
      cfg.model.code_b_m = b;
    }

    if (model_j.contains("phase_a_m")) {
      if (!model_j["phase_a_m"].is_number()) {
        throw std::invalid_argument("model.phase_a_m must be a number");
      }
      const double a = model_j["phase_a_m"].get<double>();
      if (!std::isfinite(a) || a <= 0.0) {
        throw std::invalid_argument("model.phase_a_m must be positive and finite");
      }
      cfg.model.phase_a_m = a;
    }

    if (model_j.contains("phase_b_m")) {
      if (!model_j["phase_b_m"].is_number()) {
        throw std::invalid_argument("model.phase_b_m must be a number");
      }
      const double b = model_j["phase_b_m"].get<double>();
      if (!std::isfinite(b) || b < 0.0) {
        throw std::invalid_argument("model.phase_b_m must be non-negative and finite");
      }
      cfg.model.phase_b_m = b;
    }

    if (model_j.contains("troposphere")) {
      if (!model_j["troposphere"].is_string()) {
        throw std::invalid_argument("model.troposphere must be a string");
      }
      const std::string tropo_str = model_j["troposphere"].get<std::string>();
      if (tropo_str == "standard_saastamoinen") {
        cfg.model.troposphere = TroposphereModel::StandardSaastamoinen;
      } else if (tropo_str == "off") {
        cfg.model.troposphere = TroposphereModel::Off;
      } else {
        throw std::invalid_argument(
            "model.troposphere must be 'standard_saastamoinen' or 'off' (no typo fallback)");
      }
    }

    if (model_j.contains("ionosphere")) {
      if (!model_j["ionosphere"].is_string()) {
        throw std::invalid_argument("model.ionosphere must be a string");
      }
      const std::string iono_str = model_j["ionosphere"].get<std::string>();
      if (iono_str == "gps_if") {
        cfg.model.ionosphere = IonosphereModel::GpsIf;
      } else if (iono_str == "iono_estimated") {
        throw std::invalid_argument(
            "model.ionosphere 'iono_estimated' is not supported in M3 (reserved for M5)");
      } else {
        throw std::invalid_argument(
            "Unsupported model.ionosphere '" + iono_str + "'; only 'gps_if' is supported in M3");
      }
    }

    if (cfg.model.quality_profile == models::QualityProfile::Task1Strict) {
      if (cfg.model.elevation_deg < 10.0 || cfg.model.minimum_cn0_dbhz < 30.0) {
        throw std::invalid_argument(
            "model.quality_profile 'task1_strict' requires elevation_deg >= 10.0 and minimum_cn0_dbhz >= 30.0 to guarantee course compliance");
      }
    }
  }

  // 8b. residual_atmosphere (default: short_residual)
  std::string res_atmo = "short_residual";
  if (json_data.contains("residual_atmosphere")) {
    if (!json_data["residual_atmosphere"].is_string()) {
      throw std::invalid_argument("residual_atmosphere must be a string");
    }
    res_atmo = json_data["residual_atmosphere"].get<std::string>();
  } else if (json_data.contains("model") && json_data["model"].contains("residual_atmosphere")) {
    if (!json_data["model"]["residual_atmosphere"].is_string()) {
      throw std::invalid_argument("model.residual_atmosphere must be a string");
    }
    res_atmo = json_data["model"]["residual_atmosphere"].get<std::string>();
  }

  if (res_atmo == "short_residual") {
    cfg.residual_atmosphere = "short_residual";
  } else if (res_atmo == "iono_estimated") {
    cfg.residual_atmosphere = "iono_estimated";
  } else {
    throw std::invalid_argument(
        "Unsupported residual_atmosphere '" + res_atmo + "'; supported: short_residual, iono_estimated");
  }

  if (json_data.contains("ionosphere_prior_sigma_m")) {
    if (!json_data["ionosphere_prior_sigma_m"].is_number()) {
      throw std::invalid_argument("ionosphere_prior_sigma_m must be a number");
    }
    const double sig = json_data["ionosphere_prior_sigma_m"].get<double>();
    if (!std::isfinite(sig) || sig <= 0.0) {
      throw std::invalid_argument("ionosphere_prior_sigma_m must be positive and finite");
    }
    cfg.ionosphere_prior_sigma_m = sig;
  }

  if (json_data.contains("ionosphere_rw_m2_per_s")) {
    if (!json_data["ionosphere_rw_m2_per_s"].is_number()) {
      throw std::invalid_argument("ionosphere_rw_m2_per_s must be a number");
    }
    const double q_iono = json_data["ionosphere_rw_m2_per_s"].get<double>();
    if (!std::isfinite(q_iono) || q_iono < 0.0) {
      throw std::invalid_argument("ionosphere_rw_m2_per_s must be non-negative and finite");
    }
    cfg.ionosphere_rw_m2_per_s = q_iono;
  }

  // 8c. ambiguity section
  if (json_data.contains("ambiguity")) {
    if (!json_data["ambiguity"].is_object()) {
      throw std::invalid_argument("ambiguity section must be a JSON object");
    }
    const auto& amb_j = json_data["ambiguity"];
    const std::unordered_set<std::string> amb_allowed = {
        "enabled", "min_satellites", "min_dd_directions", "min_continuous_seconds",
        "min_elevation_deg", "ratio_threshold", "max_search_nodes", "ratio_s1_epsilon",
        "ratio_s2_diff_epsilon", "max_global_residual_chi2_factor", "max_single_residual_sigma",
        "max_position_mahalanobis2", "velocity_gate_enabled", "max_velocity_mahalanobis2",
        "position_model_floor_m2", "hold", "par", "ffrt", "method", "receiver_pair_class",
        "allow_single_constellation", "allow_partial", "joint_direction_gate_enabled", "subset_mode"
    };
    check_unknown_keys(amb_j, amb_allowed, "ambiguity section");

    if (amb_j.contains("subset_mode")) {
      const auto& mode = amb_j.at("subset_mode");
      if (mode != "legacy" && mode != "shadow") {
        throw std::invalid_argument("ambiguity.subset_mode must be legacy or shadow");
      }
      if (mode == "shadow") cfg.ambiguity.options.subset_mode = ambiguity::SubsetMode::Shadow;
    }
    if (amb_j.contains("enabled")) {
      if (!amb_j["enabled"].is_boolean()) {
        throw std::invalid_argument("ambiguity.enabled must be a boolean");
      }
      cfg.ambiguity.enabled = amb_j["enabled"].get<bool>();
    }

    if (amb_j.contains("receiver_pair_class")) {
      if (!amb_j["receiver_pair_class"].is_string() ||
          amb_j["receiver_pair_class"].get<std::string>().empty()) {
        throw std::invalid_argument("ambiguity.receiver_pair_class must be a non-empty string");
      }
      cfg.receiver_pair_class = amb_j["receiver_pair_class"].get<std::string>();
    }

    if (amb_j.contains("hold")) {
      if (!amb_j["hold"].is_boolean()) {
        throw std::invalid_argument("ambiguity.hold must be a boolean");
      }
      if (amb_j["hold"].get<bool>()) {
        throw std::invalid_argument("Ambiguity hold mode is not supported in M4");
      }
      cfg.ambiguity.hold = false;
    }

    if (amb_j.contains("par")) {
      if (amb_j["par"].is_boolean() && amb_j["par"].get<bool>()) {
        throw std::invalid_argument("Partial Ambiguity Resolution (PAR) is not supported");
      } else if (amb_j["par"].is_string()) {
        const std::string par_str = amb_j["par"].get<std::string>();
        if (par_str != "off" && par_str != "none" && par_str != "false") {
          throw std::invalid_argument("Partial Ambiguity Resolution (PAR) is not supported");
        }
      }
    }

    if (amb_j.contains("ffrt")) {
      if (amb_j["ffrt"].is_boolean() && amb_j["ffrt"].get<bool>()) {
        throw std::invalid_argument("Fixed Failure Rate Ratio Test (FFRT) is not supported");
      } else if (amb_j["ffrt"].is_string()) {
        const std::string ffrt_str = amb_j["ffrt"].get<std::string>();
        if (ffrt_str != "off" && ffrt_str != "none" && ffrt_str != "false") {
          throw std::invalid_argument("Fixed Failure Rate Ratio Test (FFRT) is not supported");
        }
      }
    }

    if (amb_j.contains("method")) {
      if (!amb_j["method"].is_string() || amb_j["method"].get<std::string>() != "lambda") {
        throw std::invalid_argument("ambiguity.method must be 'lambda'");
      }
    }

    if (amb_j.contains("min_satellites")) {
      if (!amb_j["min_satellites"].is_number_integer()) {
        throw std::invalid_argument("ambiguity.min_satellites must be an integer");
      }
      const auto ms = amb_j["min_satellites"].get<std::int64_t>();
      if (ms < 6) {
        throw std::invalid_argument("ambiguity.min_satellites must be >= 6");
      }
      cfg.ambiguity.options.min_satellites = static_cast<std::size_t>(ms);
    }

    if (amb_j.contains("min_dd_directions")) {
      if (!amb_j["min_dd_directions"].is_number_integer()) {
        throw std::invalid_argument("ambiguity.min_dd_directions must be an integer");
      }
      const auto md = amb_j["min_dd_directions"].get<std::int64_t>();
      if (md < 5) {
        throw std::invalid_argument("ambiguity.min_dd_directions must be >= 5");
      }
      cfg.ambiguity.options.min_dd_directions = static_cast<std::size_t>(md);
    }

    if (amb_j.contains("min_continuous_seconds")) {
      if (!amb_j["min_continuous_seconds"].is_number()) {
        throw std::invalid_argument("ambiguity.min_continuous_seconds must be a number");
      }
      const double cs = amb_j["min_continuous_seconds"].get<double>();
      if (!std::isfinite(cs) || cs <= 0.0) {
        throw std::invalid_argument("ambiguity.min_continuous_seconds must be positive and finite");
      }
      cfg.ambiguity.options.min_continuous_seconds = cs;
    }

    if (amb_j.contains("min_elevation_deg")) {
      if (!amb_j["min_elevation_deg"].is_number()) {
        throw std::invalid_argument("ambiguity.min_elevation_deg must be a number");
      }
      const double el = amb_j["min_elevation_deg"].get<double>();
      if (!std::isfinite(el) || el < 0.0 || el > 90.0) {
        throw std::invalid_argument("ambiguity.min_elevation_deg must be in [0, 90]");
      }
      cfg.ambiguity.options.min_elevation_deg = el;
    }

    if (amb_j.contains("ratio_threshold")) {
      if (!amb_j["ratio_threshold"].is_number()) {
        throw std::invalid_argument("ambiguity.ratio_threshold must be a number");
      }
      const double rt = amb_j["ratio_threshold"].get<double>();
      if (!std::isfinite(rt) || rt <= 1.0) {
        throw std::invalid_argument("ambiguity.ratio_threshold must be > 1.0 and finite");
      }
      cfg.ambiguity.options.ratio_threshold = rt;
    }

    if (amb_j.contains("max_search_nodes")) {
      if (!amb_j["max_search_nodes"].is_number_integer()) {
        throw std::invalid_argument("ambiguity.max_search_nodes must be a positive integer");
      }
      const auto msn = amb_j["max_search_nodes"].get<std::int64_t>();
      if (msn <= 0) {
        throw std::invalid_argument("ambiguity.max_search_nodes must be positive");
      }
      cfg.ambiguity.options.max_search_nodes = static_cast<std::uint64_t>(msn);
    }

    if (amb_j.contains("ratio_s1_epsilon")) {
      if (!amb_j["ratio_s1_epsilon"].is_number()) {
        throw std::invalid_argument("ambiguity.ratio_s1_epsilon must be a number");
      }
      const double eps = amb_j["ratio_s1_epsilon"].get<double>();
      if (!std::isfinite(eps) || eps <= 0.0) {
        throw std::invalid_argument("ambiguity.ratio_s1_epsilon must be positive and finite");
      }
      cfg.ambiguity.options.ratio_s1_epsilon = eps;
    }

    if (amb_j.contains("ratio_s2_diff_epsilon")) {
      if (!amb_j["ratio_s2_diff_epsilon"].is_number()) {
        throw std::invalid_argument("ambiguity.ratio_s2_diff_epsilon must be a number");
      }
      const double eps = amb_j["ratio_s2_diff_epsilon"].get<double>();
      if (!std::isfinite(eps) || eps <= 0.0) {
        throw std::invalid_argument("ambiguity.ratio_s2_diff_epsilon must be positive and finite");
      }
      cfg.ambiguity.options.ratio_s2_diff_epsilon = eps;
    }

    if (amb_j.contains("max_global_residual_chi2_factor")) {
      if (!amb_j["max_global_residual_chi2_factor"].is_number()) {
        throw std::invalid_argument("ambiguity.max_global_residual_chi2_factor must be a number");
      }
      const double val = amb_j["max_global_residual_chi2_factor"].get<double>();
      if (!std::isfinite(val) || val <= 0.0) {
        throw std::invalid_argument("ambiguity.max_global_residual_chi2_factor must be positive and finite");
      }
      cfg.ambiguity.options.max_global_residual_chi2_factor = val;
    }

    if (amb_j.contains("max_single_residual_sigma")) {
      if (!amb_j["max_single_residual_sigma"].is_number()) {
        throw std::invalid_argument("ambiguity.max_single_residual_sigma must be a number");
      }
      const double val = amb_j["max_single_residual_sigma"].get<double>();
      if (!std::isfinite(val) || val <= 0.0) {
        throw std::invalid_argument("ambiguity.max_single_residual_sigma must be positive and finite");
      }
      cfg.ambiguity.options.max_single_residual_sigma = val;
    }

    if (amb_j.contains("max_position_mahalanobis2")) {
      if (!amb_j["max_position_mahalanobis2"].is_number()) {
        throw std::invalid_argument("ambiguity.max_position_mahalanobis2 must be a number");
      }
      const double val = amb_j["max_position_mahalanobis2"].get<double>();
      if (!std::isfinite(val) || val <= 0.0) {
        throw std::invalid_argument("ambiguity.max_position_mahalanobis2 must be positive and finite");
      }
      cfg.ambiguity.options.max_position_mahalanobis2 = val;
    }

    if (amb_j.contains("velocity_gate_enabled")) {
      if (!amb_j["velocity_gate_enabled"].is_boolean()) {
        throw std::invalid_argument("ambiguity.velocity_gate_enabled must be a boolean");
      }
      cfg.ambiguity.options.velocity_gate_enabled = amb_j["velocity_gate_enabled"].get<bool>();
    }

    if (amb_j.contains("max_velocity_mahalanobis2")) {
      if (!amb_j["max_velocity_mahalanobis2"].is_number()) {
        throw std::invalid_argument("ambiguity.max_velocity_mahalanobis2 must be a number");
      }
      const double val = amb_j["max_velocity_mahalanobis2"].get<double>();
      if (!std::isfinite(val) || val <= 0.0) {
        throw std::invalid_argument("ambiguity.max_velocity_mahalanobis2 must be positive and finite");
      }
      cfg.ambiguity.options.max_velocity_mahalanobis2 = val;
    }

    if (amb_j.contains("position_model_floor_m2")) {
      if (!amb_j["position_model_floor_m2"].is_number()) {
        throw std::invalid_argument("ambiguity.position_model_floor_m2 must be a number");
      }
      const double val = amb_j["position_model_floor_m2"].get<double>();
      if (!std::isfinite(val) || val < 0.0) {
        throw std::invalid_argument("ambiguity.position_model_floor_m2 must be non-negative and finite");
      }
      cfg.ambiguity.options.position_model_floor_m2 = val;
    }

    if (amb_j.contains("allow_single_constellation")) {
      if (!amb_j["allow_single_constellation"].is_boolean()) {
        throw std::invalid_argument("ambiguity.allow_single_constellation must be a boolean");
      }
      cfg.ambiguity.options.allow_single_constellation = amb_j["allow_single_constellation"].get<bool>();
    } else {
      cfg.ambiguity.options.allow_single_constellation = true;
    }

    if (amb_j.contains("joint_direction_gate_enabled")) {
      if (!amb_j["joint_direction_gate_enabled"].is_boolean()) {
        throw std::invalid_argument("ambiguity.joint_direction_gate_enabled must be a boolean");
      }
      cfg.ambiguity.options.joint_direction_gate_enabled = amb_j["joint_direction_gate_enabled"].get<bool>();
    }
    if (amb_j.contains("allow_partial")) {
      if (!amb_j["allow_partial"].is_boolean()) {
        throw std::invalid_argument("ambiguity.allow_partial must be a boolean");
      }
      cfg.ambiguity.options.allow_partial = amb_j["allow_partial"].get<bool>();
    } else {
      cfg.ambiguity.options.allow_partial = true;
    }
  }

  // 8d. systems (default: ["G"])
  if (json_data.contains("systems")) {
    if (!json_data["systems"].is_array() || json_data["systems"].empty()) {
      throw std::invalid_argument("systems must be a non-empty array of strings");
    }
    std::vector<std::string> parsed_systems;
    std::unordered_set<std::string> seen;
    for (const auto& item : json_data["systems"]) {
      if (!item.is_string()) {
        throw std::invalid_argument("systems elements must be strings");
      }
      const std::string s = item.get<std::string>();
      if (s != "G" && s != "C" && s != "E") {
        throw std::invalid_argument("Unsupported system '" + s + "'; supported: 'G', 'C', 'E'");
      }
      if (seen.count(s)) {
        throw std::invalid_argument("Duplicate system '" + s + "' in systems array");
      }
      seen.insert(s);
      parsed_systems.push_back(s);
    }
    cfg.systems = std::move(parsed_systems);
  }

  // Galileo 分支只验证了 RINEX，旧联合方向开关只覆盖 GPS/BDS。
  if (cfg.supports_constellation(core::Constellation::Galileo)) {
    if (cfg.input.rover.format != InputFormat::Rinex3 ||
        (cfg.input.base && cfg.input.base->format != InputFormat::Rinex3)) {
      throw std::invalid_argument("Galileo requires RINEX 3 observation input");
    }
    if (cfg.ambiguity.options.joint_direction_gate_enabled) {
      throw std::invalid_argument("joint_direction_gate_enabled only supports GPS/BDS");
    }
  }

  // 跨模块校验：SPP 和 Code-DD 禁止启用模糊度固定
  if (cfg.ambiguity.enabled &&
      (cfg.estimator == EstimatorType::SppIf || cfg.estimator == EstimatorType::SppSingle ||
       cfg.estimator == EstimatorType::CodeDd)) {
    throw std::invalid_argument(
        "Ambiguity resolution cannot be enabled for estimator '" +
        std::string(to_string(cfg.estimator)) + "'");
  }

  if (!cfg.ambiguity.enabled && cfg.ambiguity.options.subset_mode == ambiguity::SubsetMode::Shadow) {
    throw std::invalid_argument("shadow requires ambiguity.enabled");
  }

  // 9. base_station section
  if ((cfg.estimator == EstimatorType::CodeDd ||
       cfg.estimator == EstimatorType::GpsFloatWls ||
       cfg.estimator == EstimatorType::GpsFloatEkf) && !json_data.contains("base_station")) {
    throw std::invalid_argument("Estimator '" + std::string(to_string(cfg.estimator)) +
                                "' requires base_station configuration");
  }

  if (json_data.contains("base_station")) {
    if (!json_data["base_station"].is_object()) {
      throw std::invalid_argument("base_station must be a JSON object");
    }
    const auto& base_j = json_data["base_station"];
    const std::unordered_set<std::string> base_allowed = {
        "station", "ecef_m", "frame", "coordinate_epoch_year", "coordinate_source",
        "sigma_ecef_m", "receiver", "antenna", "reference", "antenna_hen_m",
        "secondary_trusted_ecef_m", "coordinate_tolerance_m"
    };
    check_unknown_keys(base_j, base_allowed, "base_station section");

    decode::BaseStationInfo info{};

    // station identity
    if (!base_j.contains("station")) {
      throw std::invalid_argument("base_station.station is required");
    }
    if (base_j["station"].is_string()) {
      info.station = {decode::StationRole::Base, base_j["station"].get<std::string>()};
    } else if (base_j["station"].is_object()) {
      const auto& st_j = base_j["station"];
      if (!st_j.contains("source") || !st_j["source"].is_string()) {
        throw std::invalid_argument("base_station.station.source must be a string");
      }
      decode::StationRole role = decode::StationRole::Base;
      if (st_j.contains("role")) {
        const std::string r_str = st_j["role"].get<std::string>();
        if (r_str != "base" && r_str != "Base") {
          throw std::invalid_argument("base_station role must be 'base'");
        }
      }
      info.station = {role, st_j["source"].get<std::string>()};
    } else {
      throw std::invalid_argument("base_station.station must be string or object");
    }

    // ecef_m
    if (!base_j.contains("ecef_m") || !base_j["ecef_m"].is_array() ||
        base_j["ecef_m"].size() != 3) {
      throw std::invalid_argument("base_station.ecef_m must be a 3-element numeric array");
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (!base_j["ecef_m"][i].is_number()) {
        throw std::invalid_argument("base_station.ecef_m elements must be numbers");
      }
      info.ecef_m[i] = base_j["ecef_m"][i].get<double>();
    }

    // frame
    if (!base_j.contains("frame") || !base_j["frame"].is_string() ||
        base_j["frame"].get<std::string>().empty()) {
      throw std::invalid_argument("base_station.frame must be a non-empty string");
    }
    info.frame = base_j["frame"].get<std::string>();

    // coordinate_epoch_year
    if (!base_j.contains("coordinate_epoch_year") ||
        !base_j["coordinate_epoch_year"].is_number()) {
      throw std::invalid_argument("base_station.coordinate_epoch_year must be a number");
    }
    info.coordinate_epoch_year = base_j["coordinate_epoch_year"].get<double>();

    // coordinate_source
    if (!base_j.contains("coordinate_source") || !base_j["coordinate_source"].is_string() ||
        base_j["coordinate_source"].get<std::string>().empty()) {
      throw std::invalid_argument("base_station.coordinate_source must be a non-empty string");
    }
    info.coordinate_source = base_j["coordinate_source"].get<std::string>();

    // receiver
    if (!base_j.contains("receiver") || !base_j["receiver"].is_string() ||
        base_j["receiver"].get<std::string>().empty()) {
      throw std::invalid_argument("base_station.receiver must be a non-empty string");
    }
    info.receiver = base_j["receiver"].get<std::string>();

    // antenna
    if (!base_j.contains("antenna") || !base_j["antenna"].is_string() ||
        base_j["antenna"].get<std::string>().empty()) {
      throw std::invalid_argument("base_station.antenna must be a non-empty string");
    }
    info.antenna = base_j["antenna"].get<std::string>();

    // reference
    if (!base_j.contains("reference") || !base_j["reference"].is_string()) {
      throw std::invalid_argument("base_station.reference must be a string");
    }
    const std::string ref_str = base_j["reference"].get<std::string>();
    if (ref_str == "monument") {
      info.reference = decode::CoordinateReference::Monument;
    } else if (ref_str == "antenna_reference_point" || ref_str == "arp") {
      info.reference = decode::CoordinateReference::AntennaReferencePoint;
    } else {
      throw std::invalid_argument(
          "base_station.reference must be 'monument' or 'antenna_reference_point'");
    }

    // antenna_hen_m (optional if ARP, but required if Monument)
    if (base_j.contains("antenna_hen_m")) {
      if (!base_j["antenna_hen_m"].is_array() || base_j["antenna_hen_m"].size() != 3) {
        throw std::invalid_argument("base_station.antenna_hen_m must be a 3-element numeric array");
      }
      for (std::size_t i = 0; i < 3; ++i) {
        if (!base_j["antenna_hen_m"][i].is_number()) {
          throw std::invalid_argument("base_station.antenna_hen_m elements must be numbers");
        }
        info.antenna_hen_m[i] = base_j["antenna_hen_m"][i].get<double>();
      }
    } else {
      info.antenna_hen_m = {0.0, 0.0, 0.0};
    }

    // sigma_ecef_m (optional)
    if (base_j.contains("sigma_ecef_m")) {
      if (!base_j["sigma_ecef_m"].is_array() || base_j["sigma_ecef_m"].size() != 3) {
        throw std::invalid_argument("base_station.sigma_ecef_m must be a 3-element numeric array");
      }
      std::array<double, 3> sig{};
      for (std::size_t i = 0; i < 3; ++i) {
        if (!base_j["sigma_ecef_m"][i].is_number()) {
          throw std::invalid_argument("base_station.sigma_ecef_m elements must be numbers");
        }
        sig[i] = base_j["sigma_ecef_m"][i].get<double>();
      }
      info.sigma_ecef_m = sig;
    }

    // 校验 base_station info
    decode::validate_station_info(info);

    // 计算 ARP ECEF 坐标
    const core::Ecef arp_ecef = compute_base_arp_ecef(info);

    // 检查第二可信坐标冲突校验
    if (base_j.contains("secondary_trusted_ecef_m")) {
      if (!base_j["secondary_trusted_ecef_m"].is_array() ||
          base_j["secondary_trusted_ecef_m"].size() != 3) {
        throw std::invalid_argument(
            "base_station.secondary_trusted_ecef_m must be a 3-element numeric array");
      }
      core::Ecef sec_arp(base_j["secondary_trusted_ecef_m"][0].get<double>(),
                         base_j["secondary_trusted_ecef_m"][1].get<double>(),
                         base_j["secondary_trusted_ecef_m"][2].get<double>());
      double tol = 0.05;
      if (base_j.contains("coordinate_tolerance_m")) {
        if (!base_j["coordinate_tolerance_m"].is_number()) {
          throw std::invalid_argument("coordinate_tolerance_m must be a number");
        }
        tol = base_j["coordinate_tolerance_m"].get<double>();
      }
      const double diff = (arp_ecef - sec_arp).norm();
      if (diff > tol) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(4)
            << "Base station coordinate conflict exceeds tolerance: diff "
            << diff << " m > tol " << tol << " m";
        throw std::invalid_argument(oss.str());
      }
    }

    // 生成稳定 coordinate_id
    std::ostringstream cid;
    cid << info.station.source << ":" << info.frame << "@"
        << std::fixed << std::setprecision(2) << info.coordinate_epoch_year
        << ":[" << std::setprecision(4) << arp_ecef.x() << "," << arp_ecef.y()
        << "," << arp_ecef.z() << "]";

    BaseStationConfig base_cfg;
    base_cfg.info = info;
    base_cfg.arp_ecef_m = arp_ecef;
    base_cfg.coordinate_id = cid.str();
    cfg.base_station = base_cfg;
  }

  // 10. output section
  if (!json_data.contains("output") || !json_data["output"].is_object()) {
    throw std::invalid_argument("Missing or invalid output section in configuration");
  }
  const auto& out_j = json_data["output"];
  check_unknown_keys(out_j, {"solution_file", "overwrite", "format", "summary_file", "manifest_file", "preparation", "console_output"}, "output section");
  if (out_j.contains("console_output")) {
    if (!out_j["console_output"].is_boolean()) throw std::invalid_argument("output.console_output must be a boolean");
    cfg.output.console_output = out_j["console_output"].get<bool>();
  }

  if (!out_j.contains("solution_file") || !out_j["solution_file"].is_string() ||
      out_j["solution_file"].get<std::string>().empty()) {
    throw std::invalid_argument("output.solution_file must be a non-empty string");
  }
  cfg.output.solution_file = resolve_path(out_j["solution_file"].get<std::string>(), config_dir);

  if (out_j.contains("summary_file")) {
    if (!out_j["summary_file"].is_string() || out_j["summary_file"].get<std::string>().empty()) {
      throw std::invalid_argument("output.summary_file must be a non-empty string");
    }
    cfg.output.summary_file = resolve_path(out_j["summary_file"].get<std::string>(), config_dir);
  } else if (out_j.contains("manifest_file")) {
    if (!out_j["manifest_file"].is_string() || out_j["manifest_file"].get<std::string>().empty()) {
      throw std::invalid_argument("output.manifest_file must be a non-empty string");
    }
    cfg.output.summary_file = resolve_path(out_j["manifest_file"].get<std::string>(), config_dir);
  } else {
    std::filesystem::path sol_p(cfg.output.solution_file);
    std::filesystem::path p_dir = sol_p.parent_path();
    if (p_dir.empty()) p_dir = ".";
    cfg.output.summary_file = (p_dir / (sol_p.stem().string() + "-summary.json")).lexically_normal().generic_string();
  }

  if (out_j.contains("overwrite")) {
    if (!out_j["overwrite"].is_boolean()) {
      throw std::invalid_argument("output.overwrite must be a boolean");
    }
    cfg.output.overwrite = out_j["overwrite"].get<bool>();
  }

  if (out_j.contains("format")) {
    if (!out_j["format"].is_string()) {
      throw std::invalid_argument("output.format must be a string");
    }
    const std::string fmt = out_j["format"].get<std::string>();
    if (fmt != "csv" && fmt != "jsonl") {
      throw std::invalid_argument("output.format must be 'csv' or 'jsonl'");
    }
    cfg.output.format = fmt;
  }

  cfg.output.preparation.overwrite = cfg.output.overwrite;

  if (out_j.contains("preparation")) {
    const auto& prep_j = out_j["preparation"];
    if (!prep_j.is_object()) {
      throw std::invalid_argument("output.preparation must be an object");
    }
    check_unknown_keys(prep_j, {
        "enabled", "schema_version", "base_observations_file",
        "rover_observations_file", "prepared_epochs_file", "summary_file", "overwrite",
        "matrix_audit_gpst_seconds", "matrix_audit_satellites"
    }, "output.preparation section");

    if (prep_j.contains("enabled")) {
      if (!prep_j["enabled"].is_boolean()) {
        throw std::invalid_argument("output.preparation.enabled must be a boolean");
      }
      cfg.output.preparation.enabled = prep_j["enabled"].get<bool>();
    }
    if (prep_j.contains("matrix_audit_gpst_seconds")) {
      const auto& times = prep_j["matrix_audit_gpst_seconds"];
      if (!times.is_array() || times.size() > 16) {
        throw std::invalid_argument("output.preparation.matrix_audit_gpst_seconds must be an array of at most 16 times");
      }
      for (const auto& time : times) {
        if (!time.is_number_integer() || time.get<std::int64_t>() <= 0) {
          throw std::invalid_argument("matrix audit GPST seconds must be positive integers");
        }
        cfg.output.preparation.matrix_audit_gpst_seconds.push_back(time.get<std::int64_t>());
      }
      if (!cfg.output.preparation.enabled) {
        throw std::invalid_argument("matrix audit requires output.preparation.enabled");
      }
    }
    if (prep_j.contains("matrix_audit_satellites")) {
      const auto& satellites = prep_j["matrix_audit_satellites"];
      if (!satellites.is_array() || satellites.size() > 64) {
        throw std::invalid_argument("output.preparation.matrix_audit_satellites must be an array of at most 64 IDs");
      }
      for (const auto& satellite : satellites) {
        if (!satellite.is_string()) {
          throw std::invalid_argument("matrix audit satellite IDs must be strings");
        }
        const auto id = satellite.get<std::string>();
        if (id.size() != 3 || (id[0] != 'G' && id[0] != 'C' && id[0] != 'E') ||
            !std::isdigit(static_cast<unsigned char>(id[1])) ||
            !std::isdigit(static_cast<unsigned char>(id[2]))) {
          throw std::invalid_argument("matrix audit satellite IDs must have form G01, C01 or E01");
        }
        cfg.output.preparation.matrix_audit_satellites.push_back(id);
      }
    }
    if (prep_j.contains("schema_version")) {
      if (!prep_j["schema_version"].is_string()) {
        throw std::invalid_argument("output.preparation.schema_version must be a string");
      }
      cfg.output.preparation.schema_version = prep_j["schema_version"].get<std::string>();
    }
    if (prep_j.contains("base_observations_file") && prep_j["base_observations_file"].is_string()) {
      cfg.output.preparation.base_observations_file =
          resolve_path(prep_j["base_observations_file"].get<std::string>(), config_dir);
    }
    if (prep_j.contains("rover_observations_file") && prep_j["rover_observations_file"].is_string()) {
      cfg.output.preparation.rover_observations_file =
          resolve_path(prep_j["rover_observations_file"].get<std::string>(), config_dir);
    }
    if (prep_j.contains("prepared_epochs_file") && prep_j["prepared_epochs_file"].is_string()) {
      cfg.output.preparation.prepared_epochs_file =
          resolve_path(prep_j["prepared_epochs_file"].get<std::string>(), config_dir);
    }
    if (prep_j.contains("summary_file") && prep_j["summary_file"].is_string()) {
      cfg.output.preparation.summary_file =
          resolve_path(prep_j["summary_file"].get<std::string>(), config_dir);
    }
    if (prep_j.contains("overwrite")) {
      if (!prep_j["overwrite"].is_boolean()) {
        throw std::invalid_argument("output.preparation.overwrite must be a boolean");
      }
      cfg.output.preparation.overwrite = prep_j["overwrite"].get<bool>();
    }
  }

  if (json_data.contains("quality_profile")) {
    if (!json_data["quality_profile"].is_string()) {
      throw std::invalid_argument("quality_profile must be a string");
    }
    const std::string qp = json_data["quality_profile"].get<std::string>();
    if (qp == "general") {
      cfg.model.quality_profile = models::QualityProfile::General;
    } else if (qp == "task1_strict") {
      cfg.model.quality_profile = models::QualityProfile::Task1Strict;
    } else {
      throw std::invalid_argument("quality_profile must be 'general' or 'task1_strict'");
    }
  }

  if (cfg.model.quality_profile == models::QualityProfile::Task1Strict) {
    if (cfg.model.elevation_deg < 10.0 || cfg.model.minimum_cn0_dbhz < 30.0) {
      throw std::invalid_argument(
          "quality_profile 'task1_strict' requires elevation_deg >= 10.0 and minimum_cn0_dbhz >= 30.0 to guarantee course compliance");
    }
  }

  // 11. 生成可复现配置摘要 (config_digest)
  std::ostringstream digest;
  digest << "schema=" << cfg.schema_version
         << ";estimator=" << to_string(cfg.estimator)
         << ";mode=" << to_string(cfg.mode)
         << ";dynamic_position_model=" << to_string(cfg.dynamic_position_model)
         << ";qa_m2_s3=" << cfg.process_noise_accel_m2_s3
         << ";qpos_m2_s=" << cfg.position_process_noise_m2_per_s
         << ";qN_cycles2_s=" << cfg.ambiguity_process_noise_cycles2_per_s
         << ";interval=" << cfg.sample_interval_s
         << ";reset_gap=" << cfg.reset_gap_s
         << ";policy=" << to_string(cfg.navigation_policy)
         << ";sync_tol_ns=" << cfg.sync.tolerance_ns
         << ";quality_profile=" << to_string(cfg.model.quality_profile)
         << ";model_el=" << cfg.model.elevation_deg
         << ";model_cn0=" << cfg.model.minimum_cn0_dbhz
         << ";tropo=" << to_string(cfg.model.troposphere)
         << ";iono=" << to_string(cfg.model.ionosphere);
  if (cfg.spp.exclude_bds_geo) digest << ";spp_exclude_bds_geo=true";
  if (cfg.estimator == EstimatorType::SppSingle) {
    digest << ";spp_single_iono_sigma_m=" << cfg.spp.single_iono_sigma_m;
  }
  digest << ";residual_atmo=" << cfg.residual_atmosphere;
  if (cfg.initialization_max_code_rms_m) {
    digest << ";init_code_rms_max=" << *cfg.initialization_max_code_rms_m;
  }
  if (cfg.initialization_max_phase_rms_m) {
    digest << ";init_phase_rms_max=" << *cfg.initialization_max_phase_rms_m;
  }
  if (cfg.residual_atmosphere == "iono_estimated") {
    digest << ":prior_sigma=" << cfg.ionosphere_prior_sigma_m
           << ":rw=" << cfg.ionosphere_rw_m2_per_s;
  }
  digest << ";ambiguity=" << (cfg.ambiguity.enabled ? "enabled" : "disabled");
  if (cfg.ambiguity.enabled) {
    digest << ":ratio=" << cfg.ambiguity.options.ratio_threshold
           << ":nodes=" << cfg.ambiguity.options.max_search_nodes
           << ":position_floor_m2=" << cfg.ambiguity.options.position_model_floor_m2
           << ":position_gate=" << cfg.ambiguity.options.max_position_mahalanobis2
           << ":velocity_gate_enabled=" << (cfg.ambiguity.options.velocity_gate_enabled ? "true" : "false")
           << ":velocity_gate=" << cfg.ambiguity.options.max_velocity_mahalanobis2;
    const auto& fix = cfg.ambiguity.options;
    digest << ":allow_partial=" << (fix.allow_partial ? "true" : "false")
           << ":allow_single_constellation=" << (fix.allow_single_constellation ? "true" : "false")
           << ":min_satellites=" << fix.min_satellites
           << ":min_dd_directions=" << fix.min_dd_directions
           << ":min_continuous_seconds=" << fix.min_continuous_seconds
           << ":min_elevation_deg=" << fix.min_elevation_deg;
    if (fix.subset_mode == ambiguity::SubsetMode::Shadow) digest << ":subset_mode=shadow";
    if (fix.joint_direction_gate_enabled) {
      digest << ":joint_direction_gate_enabled=true";
    }
  }
  if (cfg.base_station) {
    digest << ";base_id=" << cfg.base_station->coordinate_id;
  }
  digest << ";systems=";
  for (std::size_t i = 0; i < cfg.systems.size(); ++i) {
    if (i > 0) digest << ",";
    digest << cfg.systems[i];
  }
  digest << ";rover_fmt=" << to_string(cfg.input.rover.format);
  if (cfg.input.rover.data_kind.has_value()) {
    digest << ";rover_kind=" << to_string(*cfg.input.rover.data_kind);
  }
  if (cfg.input.base.has_value()) {
    digest << ";base_fmt=" << to_string(cfg.input.base->format);
    if (cfg.input.base->data_kind.has_value()) {
      digest << ";base_kind=" << to_string(*cfg.input.base->data_kind);
    }
  }
  digest << ";code_noise=" << cfg.model.code_a_m << "," << cfg.model.code_b_m
         << ";phase_noise=" << cfg.model.phase_a_m << "," << cfg.model.phase_b_m;
  if (cfg.input.bds_orbit_catalog.has_value()) {
    digest << ";bds_catalog=" << *cfg.input.bds_orbit_catalog;
  }
  if (json_data.contains("receiver_pair_class")) {
    if (!json_data["receiver_pair_class"].is_string() ||
        json_data["receiver_pair_class"].get<std::string>().empty()) {
      throw std::invalid_argument("receiver_pair_class must be a non-empty string");
    }
    cfg.receiver_pair_class = json_data["receiver_pair_class"].get<std::string>();
  }

  if (cfg.output.preparation.enabled) {
    digest << ";prep=enabled";
    for (const auto second : cfg.output.preparation.matrix_audit_gpst_seconds) {
      digest << ":audit_t=" << second;
    }
    for (const auto& satellite : cfg.output.preparation.matrix_audit_satellites) {
      digest << ":audit_sat=" << satellite;
    }
  }
  digest << ";pair_class=" << cfg.effective_receiver_pair_class();
  if (realtime) {
    digest << ";tcp=" << input_j.dump() << ";duration_s=" << std::setprecision(17) << cfg.max_duration_s
           << ";sync=" << cfg.sync.wait_timeout_s << ',' << cfg.sync.max_age_s << ',' << cfg.sync.max_epochs;
  }
  cfg.config_digest = digest.str();

  return cfg;
}

std::string SolveConfig::effective_receiver_pair_class() const noexcept {
  if (receiver_pair_class.has_value() && !receiver_pair_class->empty()) {
    return *receiver_pair_class;
  }
  std::string base_rec = base_station ? base_station->info.receiver : "";
  std::string rover_rec;
  if (input.rover.format == InputFormat::NovatelOemBinary) {
    rover_rec = "NovAtel OEM";
  }
  if (input.base && input.base->format == InputFormat::NovatelOemBinary && base_rec.empty()) {
    base_rec = "NovAtel OEM";
  }
  return models::deduce_receiver_pair_class(base_rec, rover_rec);
}

namespace {

bool is_same_or_alias_path(const std::filesystem::path& p1, const std::filesystem::path& p2) {
  if (p1.empty() || p2.empty()) return false;
  std::error_code ec1, ec2;
  const bool exists1 = std::filesystem::exists(p1, ec1);
  const bool exists2 = std::filesystem::exists(p2, ec2);

  if (exists1 && exists2) {
    std::error_code ec;
    if (std::filesystem::equivalent(p1, p2, ec)) {
      return true;
    }
  }

  auto norm1 = std::filesystem::weakly_canonical(p1, ec1);
  if (ec1) norm1 = std::filesystem::absolute(p1, ec1).lexically_normal();
  auto norm2 = std::filesystem::weakly_canonical(p2, ec2);
  if (ec2) norm2 = std::filesystem::absolute(p2, ec2).lexically_normal();

  std::string s1 = norm1.lexically_normal().string();
  std::string s2 = norm2.lexically_normal().string();

  for (char& c : s1) if (c == '/') c = '\\';
  for (char& c : s2) if (c == '/') c = '\\';

#if defined(_WIN32) || defined(__CYGWIN__)
  if (s1.size() == s2.size()) {
    return std::equal(s1.begin(), s1.end(), s2.begin(), [](char a, char b) {
      return std::tolower(static_cast<unsigned char>(a)) ==
             std::tolower(static_cast<unsigned char>(b));
    });
  }
  return false;
#else
  return s1 == s2;
#endif
}

}  // namespace

void validate_io_paths(const SolveConfig& config,
                       const std::filesystem::path& config_path) {
  // 所有路径先规范化为绝对路径再比较，覆盖 Windows 大小写别名和相对路径别名。
  struct InputPathInfo {
    std::filesystem::path path;
    std::string description;
  };
  std::vector<InputPathInfo> inputs;

  if (!config_path.empty()) {
    inputs.push_back({config_path, "config file"});
  }
  if (!config.input.rover.path.empty()) {
    inputs.push_back({config.input.rover.path, "rover observation"});
  }
  if (config.input.base.has_value() && !config.input.base->path.empty()) {
    inputs.push_back({config.input.base->path, "base observation"});
  }
  for (const auto& nav : config.input.navigation) {
    if (!nav.empty()) {
      inputs.push_back({nav, "navigation file"});
    }
  }
  if (config.input.bds_orbit_catalog.has_value() && !config.input.bds_orbit_catalog->empty()) {
    inputs.push_back({*config.input.bds_orbit_catalog, "BDS orbit catalog"});
  }

  struct OutputPathInfo {
    std::filesystem::path path;
    std::string description;
  };
  std::vector<OutputPathInfo> outputs;

  if (!config.output.solution_file.empty()) {
    outputs.push_back({config.output.solution_file, "solution output"});
    if (config.ambiguity.options.subset_mode == ambiguity::SubsetMode::Shadow) {
      outputs.push_back({config.output.solution_file + ".shadow.jsonl", "shadow diagnostics"});
    }
  }
  if (config.output.summary_file.has_value() && !config.output.summary_file->empty()) {
    outputs.push_back({*config.output.summary_file, "solution summary"});
  }
  if (config.output.preparation.enabled) {
    const auto& prep = config.output.preparation;
    if (prep.base_observations_file.has_value() && !prep.base_observations_file->empty()) {
      outputs.push_back({*prep.base_observations_file, "base observations preparation"});
    }
    if (prep.rover_observations_file.has_value() && !prep.rover_observations_file->empty()) {
      outputs.push_back({*prep.rover_observations_file, "rover observations preparation"});
    }
    if (prep.prepared_epochs_file.has_value() && !prep.prepared_epochs_file->empty()) {
      outputs.push_back({*prep.prepared_epochs_file, "prepared epochs preparation"});
    }
    if (prep.summary_file.has_value() && !prep.summary_file->empty()) {
      outputs.push_back({*prep.summary_file, "summary preparation"});
    }
  }

  // 1. 检查任何输出路径是否与输入/配置路径别名重合
  for (const auto& out : outputs) {
    for (const auto& in : inputs) {
      if (is_same_or_alias_path(out.path, in.path)) {
        throw std::invalid_argument("Output path '" + out.path.string() + "' (" + out.description +
                                    ") conflicts with input path '" + in.path.string() + "' (" + in.description + ")");
      }
    }
  }

  // 2. 检查输出路径之间是否互相重合
  for (std::size_t i = 0; i < outputs.size(); ++i) {
    for (std::size_t j = i + 1; j < outputs.size(); ++j) {
      if (is_same_or_alias_path(outputs[i].path, outputs[j].path)) {
        throw std::invalid_argument("Output path '" + outputs[i].path.string() + "' (" + outputs[i].description +
                                    ") collides with output path '" + outputs[j].path.string() + "' (" + outputs[j].description + ")");
      }
    }
  }
}

}  // namespace rtk::engine
