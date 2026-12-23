#include "rtk/engine/solution_writer.hpp"

#include <nlohmann/json.hpp>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace rtk::engine {

namespace {

std::string csv_field(const std::string& value) {
  if (value.find_first_of(",\"\r\n") == std::string::npos) return value;
  std::string escaped;
  escaped.reserve(value.size() + 2);
  escaped.push_back('"');
  for (const char ch : value) {
    if (ch == '"') escaped.push_back('"');
    escaped.push_back(ch);
  }
  escaped.push_back('"');
  return escaped;
}

std::string fit_semantics(const estimation::Solution& solution) {
  if (!solution.fit_semantics.empty()) return solution.fit_semantics;
  if (solution.status == estimation::SolutionStatus::Fixed) {
    return "float_estimator_fit;fixed_candidate_residual_separate";
  }
  return "estimator_fit";
}

std::string format_reasons(const std::vector<estimation::Reason>& reasons) {
  std::string result;
  for (std::size_t i = 0; i < reasons.size(); ++i) {
    if (i > 0) result += ";";
    result += estimation::to_string(reasons[i]);
  }
  return result;
}

std::string format_satellite(const core::SatelliteId& sat) {
  char prefix = 'U';
  switch (sat.constellation()) {
    case core::Constellation::GPS: prefix = 'G'; break;
    case core::Constellation::BeiDou: prefix = 'C'; break;
    case core::Constellation::GLONASS: prefix = 'R'; break;
    case core::Constellation::Galileo: prefix = 'E'; break;
    default: prefix = '?'; break;
  }
  std::ostringstream oss;
  oss << prefix << std::setfill('0') << std::setw(2) << sat.prn();
  return oss.str();
}

std::string format_group_diagnostics(
    const std::vector<estimation::GroupSolutionDiagnostics>& groups) {
  std::string value;
  for (std::size_t i = 0; i < groups.size(); ++i) {
    if (i != 0) value += ";";
    const auto& group = groups[i];
    value += group.group + "=";
    value += group.reference.has_value() ? format_satellite(*group.reference) : "-";
    value += ":" + std::to_string(group.satellite_count);
    value += ":" + std::to_string(group.integer_dimension);
    value += ":" + group.exclusion_reason;
  }
  return value;
}

}  // namespace

nlohmann::json solution_to_json(const estimation::Solution& sol) {
    nlohmann::json j;
    j["time"] = {
        {"seconds", sol.time.seconds()},
        {"nanoseconds", sol.time.nanoseconds()}
    };
    j["status"] = estimation::to_string(sol.status);
    j["estimator"] = sol.estimator;
    j["state_model"] = sol.state_model;
    j["fit_semantics"] = fit_semantics(sol);
    j["fixed_residual_weighted_sse"] =
        (sol.fixed_residual_weighted_sse && std::isfinite(*sol.fixed_residual_weighted_sse))
            ? nlohmann::json(*sol.fixed_residual_weighted_sse) : nullptr;
    j["fixed_residual_rows"] = sol.fixed_residual_rows
                                   ? nlohmann::json(*sol.fixed_residual_rows) : nullptr;
    j["used_systems"] = sol.used_systems;
    if (!sol.system_clock_biases_m.empty()) {
      j["system_clock_biases_m"] = sol.system_clock_biases_m;
    }

    if (sol.position_ecef_m.has_value() && sol.position_ecef_m->allFinite()) {
      j["position_ecef_m"] = {
          sol.position_ecef_m->x(),
          sol.position_ecef_m->y(),
          sol.position_ecef_m->z()
      };
    } else {
      j["position_ecef_m"] = nullptr;
    }

    if (sol.velocity_ecef_m_s.has_value() && sol.velocity_ecef_m_s->allFinite()) {
      j["velocity_ecef_m_s"] = {
          sol.velocity_ecef_m_s->x(),
          sol.velocity_ecef_m_s->y(),
          sol.velocity_ecef_m_s->z()
      };
    } else {
      j["velocity_ecef_m_s"] = nullptr;
    }

    if (sol.position_covariance_m2.has_value() && sol.position_covariance_m2->allFinite()) {
      const auto& cov = *sol.position_covariance_m2;
      j["position_covariance_m2"] = {
          {cov(0, 0), cov(0, 1), cov(0, 2)},
          {cov(1, 0), cov(1, 1), cov(1, 2)},
          {cov(2, 0), cov(2, 1), cov(2, 2)}
      };
    } else {
      j["position_covariance_m2"] = nullptr;
    }

    if (sol.status == estimation::SolutionStatus::Fixed) {
      j["covariance_type"] = "conditional_on_integers_and_base";
    } else if (sol.status == estimation::SolutionStatus::Float ||
               sol.status == estimation::SolutionStatus::Dgnss) {
      j["covariance_type"] = "conditional_on_base";
    } else if (sol.status == estimation::SolutionStatus::Spp) {
      j["covariance_type"] = "spp_model";
    } else {
      j["covariance_type"] = nullptr;
    }

    if (sol.clock_bias_m.has_value() && std::isfinite(*sol.clock_bias_m)) {
      j["clock_bias_m"] = *sol.clock_bias_m;
    } else {
      j["clock_bias_m"] = nullptr;
    }

    if (sol.isb_m.has_value() && std::isfinite(*sol.isb_m)) {
      j["isb_m"] = *sol.isb_m;
    } else {
      j["isb_m"] = nullptr;
    }

    j["fit"] = {
        {"rows", sol.fit.rows},
        {"rank", sol.fit.rank},
        {"dof", sol.fit.dof},
        {"weighted_sse", sol.fit.weighted_sse},
        {"prior_rows", sol.fit.prior_rows},
        {"prior_weighted_sse", sol.fit.prior_weighted_sse},
        {"variance_factor", (sol.fit.variance_factor && std::isfinite(*sol.fit.variance_factor)) ? nlohmann::json(*sol.fit.variance_factor) : nullptr},
        {"code_rms_m", (sol.fit.code_rms_m && std::isfinite(*sol.fit.code_rms_m)) ? nlohmann::json(*sol.fit.code_rms_m) : nullptr},
        {"phase_rms_m", (sol.fit.phase_rms_m && std::isfinite(*sol.fit.phase_rms_m)) ? nlohmann::json(*sol.fit.phase_rms_m) : nullptr},
        {"spp_pdop", (sol.fit.spp_pdop && std::isfinite(*sol.fit.spp_pdop)) ? nlohmann::json(*sol.fit.spp_pdop) : nullptr}
    };

    j["base_dt_s"] = (sol.base_dt_s && std::isfinite(*sol.base_dt_s)) ? nlohmann::json(*sol.base_dt_s) : nullptr;
    j["wait_s"] = (sol.wait_s && std::isfinite(*sol.wait_s)) ? nlohmann::json(*sol.wait_s) : nullptr;

    nlohmann::json r_arr = nlohmann::json::array();
    for (const auto& r : sol.reasons) {
      r_arr.push_back(estimation::to_string(r));
    }
    j["reasons"] = r_arr;

    j["reference_satellite"] = sol.reference_satellite.has_value() ? nlohmann::json(format_satellite(*sol.reference_satellite)) : nullptr;
    j["ambiguity_count"] = sol.ambiguity_count.has_value() ? nlohmann::json(*sol.ambiguity_count) : nullptr;
    j["state_dimension"] = sol.state_dimension.has_value() ? nlohmann::json(*sol.state_dimension) : nullptr;
    j["filter_action"] = sol.filter_action.empty() ? nullptr : nlohmann::json(sol.filter_action);
    j["nis"] = (sol.nis && std::isfinite(*sol.nis)) ? nlohmann::json(*sol.nis) : nullptr;
    j["nis_threshold"] = (sol.nis_threshold && std::isfinite(*sol.nis_threshold)) ? nlohmann::json(*sol.nis_threshold) : nullptr;
    j["ratio"] = (sol.ratio && std::isfinite(*sol.ratio)) ? nlohmann::json(*sol.ratio) : nullptr;
    j["s1"] = (sol.s1 && std::isfinite(*sol.s1)) ? nlohmann::json(*sol.s1) : nullptr;
    j["s2"] = (sol.s2 && std::isfinite(*sol.s2)) ? nlohmann::json(*sol.s2) : nullptr;
    j["ephemeris_ids"] = sol.ephemeris_ids;
    j["fix_reason"] = sol.fix_reason.empty() ? nullptr : nlohmann::json(sol.fix_reason);
    j["candidate_diagnostics"] = sol.candidate_diagnostics.empty()
                                      ? nullptr : nlohmann::json(sol.candidate_diagnostics);
    j["ambiguity_dimension"] = sol.ambiguity_dimension ? nlohmann::json(*sol.ambiguity_dimension) : nullptr;
    j["search_nodes_budget"] = sol.search_nodes_budget ? nlohmann::json(*sol.search_nodes_budget) : nullptr;
    j["search_nodes_visited"] = sol.search_nodes_visited ? nlohmann::json(*sol.search_nodes_visited) : nullptr;
    if (sol.base_uncertainty_m2.has_value()) {
      const auto& bu = *sol.base_uncertainty_m2;
      j["base_uncertainty_m2"] = {
          {bu(0, 0), bu(0, 1), bu(0, 2)},
          {bu(1, 0), bu(1, 1), bu(1, 2)},
          {bu(2, 0), bu(2, 1), bu(2, 2)}
      };
    } else {
      j["base_uncertainty_m2"] = nullptr;
    }
    j["ambiguity_identities"] = sol.ambiguity_identities;
    j["fixed_integers"] = sol.fixed_integers;
    j["fixed_ambiguity_identities"] = sol.fixed_ambiguity_identities;
    nlohmann::json group_array = nlohmann::json::array();
    for (const auto& group : sol.group_diagnostics) {
      group_array.push_back({
          {"group", group.group},
          {"reference", group.reference.has_value()
                            ? nlohmann::json(format_satellite(*group.reference))
                            : nlohmann::json(nullptr)},
          {"satellite_count", group.satellite_count},
          {"integer_dimension", group.integer_dimension},
          {"exclusion_reason", group.exclusion_reason.empty()
                                   ? nlohmann::json(nullptr)
                                   : nlohmann::json(group.exclusion_reason)}});
    }
    j["group_diagnostics"] = std::move(group_array);

    return j;
}

SolutionWriter::SolutionWriter(const OutputConfig& config)
    : config_(config), target_path_(config.solution_file) {
  if (target_path_.empty()) {
    throw std::invalid_argument("Solution output path cannot be empty");
  }

  if (std::filesystem::exists(target_path_) && !config_.overwrite) {
    throw std::runtime_error("Solution output file exists and overwrite is false: " +
                             target_path_.string());
  }

  if (target_path_.has_parent_path()) {
    std::filesystem::create_directories(target_path_.parent_path());
  }

  temp_path_ = target_path_.string() + ".tmp." + std::to_string(reinterpret_cast<std::uintptr_t>(this));
  stream_.open(temp_path_, std::ios::out | std::ios::trunc);
  if (!stream_.is_open()) {
    throw std::runtime_error("Failed to open solution output file for writing: " +
                             temp_path_.string());
  }

  if (config_.format == "csv") {
    stream_ << "time_gpst_s,time_gpst_ns,status,estimator,x_m,y_m,z_m,"
               "vx_m_s,vy_m_s,vz_m_s,"
               "cov_xx,cov_xy,cov_xz,cov_yy,cov_yz,cov_zz,cov_type,clock_bias_m,isb_m,"
               "rows,rank,dof,weighted_sse,variance_factor,code_rms_m,spp_pdop,"
               "base_dt_s,wait_s,reasons,phase_rms_m,ref_sat,ambiguities,state_dim,"
               "filter_action,nis,nis_threshold,ratio,s1,s2,ephemeris_ids,"
               "fix_reason,amb_dim,search_nodes_budget,search_nodes_visited,"
               "base_sigma_xx,base_sigma_yy,base_sigma_zz,ambiguity_identities,fixed_integers,group_diagnostics,candidate_diagnostics,"
               "fixed_ambiguity_identities,state_model,fit_semantics,fixed_residual_weighted_sse,fixed_residual_rows\n";
  } else if (config_.format != "jsonl") {
    throw std::invalid_argument("Unsupported solution output format: " + config_.format);
  }
}

SolutionWriter::~SolutionWriter() {
  if (!closed_) {
    if (stream_.is_open()) {
      stream_.close();
    }
    if (!failed_) {
      std::error_code ec;
      std::filesystem::remove(temp_path_, ec);
    }
  }
}

SolutionWriter::SolutionWriter(SolutionWriter&& other) noexcept
    : config_(std::move(other.config_)),
      target_path_(std::move(other.target_path_)),
      temp_path_(std::move(other.temp_path_)),
      stream_(std::move(other.stream_)),
      closed_(other.closed_),
      failed_(other.failed_),
      count_(other.count_) {
  other.closed_ = true;
}

SolutionWriter& SolutionWriter::operator=(SolutionWriter&& other) noexcept {
  if (this != &other) {
    if (!closed_) {
      if (stream_.is_open()) {
        stream_.close();
      }
      if (!failed_) {
        std::error_code ec;
        std::filesystem::remove(temp_path_, ec);
      }
    }
    config_ = std::move(other.config_);
    target_path_ = std::move(other.target_path_);
    temp_path_ = std::move(other.temp_path_);
    stream_ = std::move(other.stream_);
    closed_ = other.closed_;
    failed_ = other.failed_;
    count_ = other.count_;
    other.closed_ = true;
  }
  return *this;
}

void SolutionWriter::write(const estimation::Solution& sol) {
  // CSV 与 JSONL 共用同一 Solution 语义：有限值按单位字段输出，缺失值保持空/null，
  // 从而让失败解仍能被审计而不会伪造坐标或统计量。
  if (closed_ || !stream_.is_open()) {
    throw std::runtime_error("Attempted to write to a closed SolutionWriter");
  }

  if (config_.format == "csv") {
    stream_ << sol.time.seconds() << ","
            << sol.time.nanoseconds() << ","
            << csv_field(std::string(estimation::to_string(sol.status))) << ","
            << csv_field(sol.estimator) << ",";

    if (sol.position_ecef_m.has_value() && sol.position_ecef_m->allFinite()) {
      stream_ << std::fixed << std::setprecision(4)
              << sol.position_ecef_m->x() << ","
              << sol.position_ecef_m->y() << ","
              << sol.position_ecef_m->z() << ",";
    } else {
      stream_ << ",,,";
    }

    if (sol.velocity_ecef_m_s.has_value() && sol.velocity_ecef_m_s->allFinite()) {
      stream_ << std::fixed << std::setprecision(4)
              << sol.velocity_ecef_m_s->x() << ","
              << sol.velocity_ecef_m_s->y() << ","
              << sol.velocity_ecef_m_s->z() << ",";
    } else {
      stream_ << ",,,";
    }

    if (sol.position_covariance_m2.has_value() && sol.position_covariance_m2->allFinite()) {
      const auto& cov = *sol.position_covariance_m2;
      stream_ << std::scientific << std::setprecision(6)
              << cov(0, 0) << "," << cov(0, 1) << "," << cov(0, 2) << ","
              << cov(1, 1) << "," << cov(1, 2) << "," << cov(2, 2) << ",";
    } else {
      stream_ << ",,,,,,";
    }

    if (sol.status == estimation::SolutionStatus::Fixed) {
      stream_ << "conditional_on_integers_and_base,";
    } else if (sol.status == estimation::SolutionStatus::Float ||
               sol.status == estimation::SolutionStatus::Dgnss) {
      stream_ << "conditional_on_base,";
    } else if (sol.status == estimation::SolutionStatus::Spp) {
      stream_ << "spp_model,";
    } else {
      stream_ << ",";
    }

    if (sol.clock_bias_m.has_value() && std::isfinite(*sol.clock_bias_m)) {
      stream_ << std::fixed << std::setprecision(4) << *sol.clock_bias_m << ",";
    } else {
      stream_ << ",";
    }

    if (sol.isb_m.has_value() && std::isfinite(*sol.isb_m)) {
      stream_ << std::fixed << std::setprecision(4) << *sol.isb_m << ",";
    } else {
      stream_ << ",";
    }

    stream_ << sol.fit.rows << ","
            << sol.fit.rank << ","
            << sol.fit.dof << ","
            << std::fixed << std::setprecision(4) << sol.fit.weighted_sse << ",";

    if (sol.fit.variance_factor.has_value() && std::isfinite(*sol.fit.variance_factor)) {
      stream_ << std::fixed << std::setprecision(4) << *sol.fit.variance_factor << ",";
    } else {
      stream_ << ",";
    }

    if (sol.fit.code_rms_m.has_value() && std::isfinite(*sol.fit.code_rms_m)) {
      stream_ << std::fixed << std::setprecision(4) << *sol.fit.code_rms_m << ",";
    } else {
      stream_ << ",";
    }

    if (sol.fit.spp_pdop.has_value() && std::isfinite(*sol.fit.spp_pdop)) {
      stream_ << std::fixed << std::setprecision(2) << *sol.fit.spp_pdop << ",";
    } else {
      stream_ << ",";
    }

    if (sol.base_dt_s.has_value() && std::isfinite(*sol.base_dt_s)) {
      stream_ << std::fixed << std::setprecision(6) << *sol.base_dt_s << ",";
    } else {
      stream_ << ",";
    }

    if (sol.wait_s.has_value() && std::isfinite(*sol.wait_s)) {
      stream_ << std::fixed << std::setprecision(6) << *sol.wait_s << ",";
    } else {
      stream_ << ",";
    }

    stream_ << csv_field(format_reasons(sol.reasons)) << ",";

    // phase_rms_m
    if (sol.fit.phase_rms_m.has_value() && std::isfinite(*sol.fit.phase_rms_m)) {
      stream_ << std::fixed << std::setprecision(6) << *sol.fit.phase_rms_m << ",";
    } else {
      stream_ << ",";
    }

    // ref_sat
    if (sol.reference_satellite.has_value()) {
      stream_ << csv_field(format_satellite(*sol.reference_satellite)) << ",";
    } else {
      stream_ << ",";
    }

    // ambiguities
    if (sol.ambiguity_count.has_value()) {
      stream_ << *sol.ambiguity_count << ",";
    } else {
      stream_ << ",";
    }

    // state_dim
    if (sol.state_dimension.has_value()) {
      stream_ << *sol.state_dimension << ",";
    } else {
      stream_ << ",";
    }

    // filter_action
    stream_ << csv_field(sol.filter_action) << ",";

    // nis
    if (sol.nis.has_value() && std::isfinite(*sol.nis)) {
      stream_ << std::fixed << std::setprecision(4) << *sol.nis << ",";
    } else {
      stream_ << ",";
    }

    // nis_threshold
    if (sol.nis_threshold.has_value() && std::isfinite(*sol.nis_threshold)) {
      stream_ << std::fixed << std::setprecision(4) << *sol.nis_threshold << ",";
    } else {
      stream_ << ",";
    }

    // ratio
    if (sol.ratio.has_value() && std::isfinite(*sol.ratio)) {
      stream_ << std::defaultfloat
              << std::setprecision(std::numeric_limits<double>::max_digits10)
              << *sol.ratio << ",";
    } else {
      stream_ << ",";
    }

    // Keep full double precision for integer search costs so they round-trip.
    if (sol.s1.has_value() && std::isfinite(*sol.s1)) {
      stream_ << std::scientific
              << std::setprecision(std::numeric_limits<double>::max_digits10)
              << *sol.s1 << ",";
    } else {
      stream_ << ",";
    }

    // s2 (high precision scientific)
    if (sol.s2.has_value() && std::isfinite(*sol.s2)) {
      stream_ << std::scientific
              << std::setprecision(std::numeric_limits<double>::max_digits10)
              << *sol.s2 << ",";
    } else {
      stream_ << ",";
    }

    // ephemeris_ids: 拼接分号
    std::string eph_str;
    for (std::size_t i = 0; i < sol.ephemeris_ids.size(); ++i) {
      if (i > 0) eph_str += ";";
      eph_str += sol.ephemeris_ids[i];
    }
    stream_ << csv_field(eph_str) << ",";

    // fix_reason
    stream_ << csv_field(sol.fix_reason) << ",";

    // amb_dim
    if (sol.ambiguity_dimension.has_value()) {
      stream_ << *sol.ambiguity_dimension << ",";
    } else {
      stream_ << ",";
    }

    // search_nodes_budget
    if (sol.search_nodes_budget.has_value()) {
      stream_ << *sol.search_nodes_budget << ",";
    } else {
      stream_ << ",";
    }

    // search_nodes_visited
    if (sol.search_nodes_visited.has_value()) {
      stream_ << *sol.search_nodes_visited << ",";
    } else {
      stream_ << ",";
    }

    // base_sigma_xx, yy, zz
    if (sol.base_uncertainty_m2.has_value()) {
      const auto& bu = *sol.base_uncertainty_m2;
      stream_ << std::scientific << std::setprecision(6)
              << bu(0, 0) << "," << bu(1, 1) << "," << bu(2, 2) << ",";
    } else {
      stream_ << ",,,";
    }

    // ambiguity_identities: 拼接分号
    std::string amb_id_str;
    for (std::size_t i = 0; i < sol.ambiguity_identities.size(); ++i) {
      if (i > 0) amb_id_str += ";";
      amb_id_str += sol.ambiguity_identities[i];
    }
    stream_ << csv_field(amb_id_str) << ",";

    std::string fix_int_str;
    for (std::size_t i = 0; i < sol.fixed_integers.size(); ++i) {
      if (i > 0) fix_int_str += ";";
      fix_int_str += std::to_string(sol.fixed_integers[i]);
    }
    std::string fixed_amb_id_str;
    for (std::size_t i = 0; i < sol.fixed_ambiguity_identities.size(); ++i) {
      if (i > 0) fixed_amb_id_str += ";";
      fixed_amb_id_str += sol.fixed_ambiguity_identities[i];
    }
    stream_ << fix_int_str << "," << csv_field(format_group_diagnostics(sol.group_diagnostics)) << ","
            << csv_field(sol.candidate_diagnostics) << ","
            << csv_field(fixed_amb_id_str) << ","
            << csv_field(sol.state_model) << ","
            << csv_field(fit_semantics(sol)) << ",";
    if (sol.fixed_residual_weighted_sse.has_value() && std::isfinite(*sol.fixed_residual_weighted_sse)) {
      stream_ << std::scientific << std::setprecision(std::numeric_limits<double>::max_digits10)
              << *sol.fixed_residual_weighted_sse;
    }
    stream_ << ",";
    if (sol.fixed_residual_rows.has_value()) stream_ << *sol.fixed_residual_rows;
    stream_ << "\n";
  } else {
    // jsonl
    stream_ << solution_to_json(sol).dump() << "\n";

  }

  if (!stream_.good()) {
    throw std::runtime_error("Write operation failed on file: " + temp_path_.string());
  }
  ++count_;
}

void SolutionWriter::write_json(const nlohmann::json& record) {
  if (config_.format != "jsonl" || closed_ || !stream_.is_open()) {
    throw std::logic_error("Expected open JSONL writer");
  }
  stream_ << record.dump() << '\n';
  if (!stream_.good()) throw std::runtime_error("Cannot write " + temp_path_.string());
  ++count_;
}

void SolutionWriter::finalize() {
  if (closed_) return;

  stream_.flush();
  if (!stream_.good()) {
    stream_.close();
    failed_ = true;
    throw std::runtime_error("Failed flushing solution output to disk: " + temp_path_.string() +
                             ". Temporary file preserved at: " + temp_path_.string());
  }
  stream_.close();
  if (!stream_) {
    failed_ = true;
    throw std::runtime_error("Failed closing temporary solution output file: " + temp_path_.string() +
                             ". Temporary file preserved at: " + temp_path_.string());
  }

  // 先关闭暂存文件，再将目标改名为备份并提交暂存文件；提交失败时尝试恢复原目标。
  std::error_code ec;
  const bool target_exists = std::filesystem::exists(target_path_, ec);

  if (!target_exists) {
    std::filesystem::rename(temp_path_, target_path_, ec);
    if (ec) {
      failed_ = true;
      throw std::runtime_error("Failed committing output file to final path: " +
                               target_path_.string() + " (" + ec.message() +
                               "). Temporary file preserved at: " + temp_path_.string());
    }
  } else {
    // Target exists and overwrite is true. Safe replacement with backup and rollback.
    const auto backup_path = target_path_.string() + ".bak." +
                             std::to_string(reinterpret_cast<std::uintptr_t>(this));
    std::filesystem::remove(backup_path, ec);

    std::filesystem::rename(target_path_, backup_path, ec);
    if (ec) {
      failed_ = true;
      throw std::runtime_error("Failed backing up existing target file before replacement: " +
                               target_path_.string() + " (" + ec.message() +
                               "). Temporary file preserved at: " + temp_path_.string());
    }

    std::filesystem::rename(temp_path_, target_path_, ec);
    if (ec) {
      failed_ = true;
      std::error_code rollback_ec;
      std::filesystem::rename(backup_path, target_path_, rollback_ec);
      throw std::runtime_error("Failed committing output file to final path: " +
                               target_path_.string() + " (" + ec.message() +
                               (rollback_ec ? "; rollback failed: " + rollback_ec.message() : "; successfully rolled back target") +
                               "). Temporary file preserved at: " + temp_path_.string());
    }

    // Successfully committed! Clean up backup
    std::filesystem::remove(backup_path, ec);
  }

  closed_ = true;
}

void SolutionWriter::close() {
  finalize();
}

}  // namespace rtk::engine
