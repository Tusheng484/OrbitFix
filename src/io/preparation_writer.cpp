#include "rtk/io/preparation_writer.hpp"
#include "rtk/core/time_system.hpp"

#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <set>

namespace rtk::io {

namespace {

nlohmann::json safe_float(const std::optional<double>& val) {
  if (!val.has_value() || !std::isfinite(*val)) {
    return nullptr;
  }
  return *val;
}

nlohmann::json safe_float(double val) {
  if (!std::isfinite(val)) {
    return nullptr;
  }
  return val;
}

std::string sat_to_string(const core::SatelliteId& sat) {
  char sys = 'X';
  switch (sat.constellation()) {
    case core::Constellation::GPS: sys = 'G'; break;
    case core::Constellation::BeiDou: sys = 'C'; break;
    case core::Constellation::GLONASS: sys = 'R'; break;
    case core::Constellation::Galileo: sys = 'E'; break;
    case core::Constellation::QZSS: sys = 'J'; break;
    case core::Constellation::SBAS: sys = 'S'; break;
    case core::Constellation::IRNSS: sys = 'I'; break;
    default: sys = 'X'; break;
  }
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%c%02u", sys, static_cast<unsigned>(sat.prn()));
  return std::string(buf);
}

std::string_view orbit_name(navigation::OrbitClass orbit) {
  switch (orbit) {
    case navigation::OrbitClass::Meo: return "MEO";
    case navigation::OrbitClass::Igso: return "IGSO";
    case navigation::OrbitClass::Geo: return "GEO";
  }
  return "unknown";
}

std::string signal_suffix(const core::SignalId& sig) {
  using B = core::FrequencyBand;
  switch (sig.band()) {
    case B::L1: return "1C";
    case B::L2: return "2W";
    case B::E1: return "1C";
    case B::E5b: return "7Q";
    case B::B1: return "2I";
    case B::B3: return "6I";
    default: return "XX";
  }
}

std::string full_signal_name(const core::SignalId& sig) {
  char sys = 'X';
  switch (sig.constellation()) {
    case core::Constellation::GPS: sys = 'G'; break;
    case core::Constellation::BeiDou: sys = 'C'; break;
    case core::Constellation::GLONASS: sys = 'R'; break;
    case core::Constellation::Galileo: sys = 'E'; break;
    default: sys = 'X'; break;
  }
  return std::string(1, sys) + signal_suffix(sig);
}

nlohmann::json serialize_matrix_audit(
    const engine::MatrixAuditSnapshot& audit,
    const std::vector<std::string>& selected_satellites) {
  if (!audit.error.empty()) return {{"error", audit.error}};
  const auto& dd = audit.system;
  const auto& layout = audit.layout;
  std::set<std::string> selected(selected_satellites.begin(), selected_satellites.end());
  nlohmann::json columns = nlohmann::json::array();
  for (const char* axis : {"X_m", "Y_m", "Z_m"}) columns.push_back({{"id", axis}, {"unit", "m"}});
  if (layout.kinematic) {
    for (const char* axis : {"Vx_m_s", "Vy_m_s", "Vz_m_s"}) {
      columns.push_back({{"id", axis}, {"unit", "m/s"}});
    }
  }
  for (const auto& amb : layout.ambiguities) {
    columns.push_back({
        {"id", "N:" + sat_to_string(amb.target) + ":" +
                   sat_to_string(amb.reference) + ":" + full_signal_name(amb.signal)},
        {"unit", "cycle"}, {"bias_class", amb.bias_class},
        {"group", amb.group ? amb.group->bias_class : "legacy"},
        {"arc_target_base", amb.target_base.number},
        {"arc_target_rover", amb.target_rover.number},
        {"arc_reference_base", amb.reference_base.number},
        {"arc_reference_rover", amb.reference_rover.number}});
  }
  for (const auto& iono : layout.ionospheres) {
    columns.push_back({
        {"id", "I:" + sat_to_string(iono.target) + ":" +
                   sat_to_string(iono.reference)},
        {"unit", "m"}, {"group", iono.group.bias_class}});
  }
  nlohmann::json rows = nlohmann::json::array();
  nlohmann::json h = nlohmann::json::array();
  nlohmann::json l = nlohmann::json::array();
  std::vector<Eigen::Index> kept;
  for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(dd.rows.size()); ++i) {
    const auto& id = dd.rows[static_cast<std::size_t>(i)];
    if (!selected.empty() && !selected.count(sat_to_string(id.target)) &&
        !selected.count(sat_to_string(id.reference))) continue;
    kept.push_back(i);
    rows.push_back({{"group", id.group.bias_class},
                    {"signal", full_signal_name(id.signal)},
                    {"target", sat_to_string(id.target)},
                    {"reference", sat_to_string(id.reference)},
                    {"kind", id.carrier_phase ? "phase" : "code"},
                    {"unit", "m"}});
    nlohmann::json h_row = nlohmann::json::array();
    for (Eigen::Index j = 0; j < dd.jacobian.cols(); ++j) {
      h_row.push_back(safe_float(dd.jacobian(i, j)));
    }
    h.push_back(h_row);
    l.push_back(safe_float(dd.residual_m(i)));
  }
  nlohmann::json r = nlohmann::json::array();
  for (const auto i : kept) {
    nlohmann::json r_row = nlohmann::json::array();
    for (const auto j : kept) r_row.push_back(safe_float(dd.covariance_m2(i, j)));
    r.push_back(r_row);
  }
  nlohmann::json prior = nlohmann::json::array();
  for (int k = 0; k < layout.num_ionospheres(); ++k) {
    const int col = layout.num_pos_states() + layout.num_ambiguities() + k;
    prior.push_back({{"column", col}, {"coefficient", 1.0 / audit.ionosphere_prior_sigma_m},
                     {"residual", -audit.state(col) / audit.ionosphere_prior_sigma_m},
                     {"unit", "normalized"}});
  }
  return {{"columns", columns}, {"rows", rows}, {"H", h}, {"L_m", l},
          {"R_m2", r}, {"prior_rows", prior},
          {"row_order", "group:P1,P2,L1,L2"}};
}

nlohmann::json serialize_observation(const decode::MeasurementEpoch& epoch,
                                     const std::string& schema_version,
                                     const char* role_str) {
  const auto gps_week = epoch.time.to_gps_week();
  const double tow_s = static_cast<double>(gps_week.seconds_of_week) +
                       static_cast<double>(gps_week.nanoseconds) * 1e-9;
  nlohmann::json signals_arr = nlohmann::json::array();

  for (const auto& m : epoch.signals) {
    const std::string sys(1, core::constellation_code(m.satellite.constellation()));
    signals_arr.push_back({
        {"system", sys},
        {"prn", m.satellite.prn()},
        {"signal", signal_suffix(m.signal)},
        {"frequency_hz", safe_float(m.frequency_hz)},
        {"pseudorange_m", safe_float(m.pseudorange_m)},
        {"raw_phase_cycles", safe_float(m.raw_phase_cycles)},
        {"phase_cycles", safe_float(m.phase_cycles)},
        {"doppler_hz", safe_float(m.doppler_hz)},
        {"cn0_dbhz", safe_float(m.cn0_dbhz)},
        {"units", {
            {"pseudorange", "meters"},
            {"phase", "cycles"},
            {"doppler", "hertz"},
            {"cn0", "dB-Hz"}
        }},
        {"loss_of_lock", m.loss_of_lock.has_value() ? nlohmann::json(*m.loss_of_lock) : nullptr},
        {"half_cycle_ambiguous", m.half_cycle_ambiguous.has_value() ? nlohmann::json(*m.half_cycle_ambiguous) : nullptr},
        {"rinex_lli", m.rinex_lli.has_value() ? nlohmann::json(*m.rinex_lli) : nullptr},
        {"rinex_ssi", m.rinex_ssi.has_value() ? nlohmann::json(*m.rinex_ssi) : nullptr},
        {"tracking", {
            {"lock_seconds", safe_float(m.tracking.lock_seconds)},
            {"half_cycle_added", m.tracking.half_cycle_added.has_value() ? nlohmann::json(*m.tracking.half_cycle_added) : nullptr},
            {"code_locked", m.tracking.code_locked.has_value() ? nlohmann::json(*m.tracking.code_locked) : nullptr},
            {"phase_locked", m.tracking.phase_locked.has_value() ? nlohmann::json(*m.tracking.phase_locked) : nullptr},
            {"raw_status", m.tracking.raw_status.has_value() ? nlohmann::json(*m.tracking.raw_status) : nullptr}
        }}
    });
  }

  return nlohmann::json{
      {"schema_version", schema_version},
      {"kind", "station_observation"},
      {"station_id", epoch.station.source},
      {"role", role_str},
      {"time", {
          {"gps_seconds", epoch.time.seconds()},
          {"nanoseconds", epoch.time.nanoseconds()},
          {"week", gps_week.week},
          {"tow_s", safe_float(tow_s)}
      }},
      {"completion", {
          {"generation", epoch.completion.generation},
          {"sequence", epoch.completion.sequence},
          {"arrival_ns", epoch.completion.arrival_ns}
      }},
      {"receiver_reset", epoch.receiver_reset},
      {"unsupported_satellites", epoch.unsupported_satellites},
      {"unsupported_signals", epoch.unsupported_signals},
      {"signals", signals_arr}
  };
}

nlohmann::json serialize_station_preparation(const engine::StationPreparation& prep) {
  nlohmann::json used_arr = nlohmann::json::array();
  for (const auto& sat : prep.used_satellites) {
    used_arr.push_back(sat_to_string(sat));
  }

  nlohmann::json rej_arr = nlohmann::json::array();
  for (const auto& sat : prep.rejected_satellites) {
    rej_arr.push_back(sat_to_string(sat));
  }

  nlohmann::json reasons_obj = nlohmann::json::object();
  for (const auto& [sat, reason] : prep.rejection_reasons) {
    reasons_obj[sat_to_string(sat)] = estimation::to_string(reason);
  }

  nlohmann::json spp_reasons_arr = nlohmann::json::array();
  for (const auto& r : prep.spp_solution.reasons) {
    spp_reasons_arr.push_back(estimation::to_string(r));
  }

  nlohmann::json geom_obj = nlohmann::json::object();
  for (const auto& [sat, g] : prep.geometries) {
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    const auto tx_week = g.transmit_time.to_gps_week();
    const double tx_tow_s = static_cast<double>(tx_week.seconds_of_week) +
                            static_cast<double>(tx_week.nanoseconds) * 1e-9;
    geom_obj[sat_to_string(sat)] = nlohmann::json{
        {"elevation_deg", safe_float(g.elevation_rad * kRadToDeg)},
        {"azimuth_deg", safe_float(g.azimuth_rad * kRadToDeg)},
        {"distance_m", safe_float(g.range_m)},
        {"los_ecef", nlohmann::json::array({
            safe_float(g.los_receiver_to_satellite.x()),
            safe_float(g.los_receiver_to_satellite.y()),
            safe_float(g.los_receiver_to_satellite.z())
        })},
        {"satellite_receive_ecef_m", nlohmann::json::array({
            safe_float(g.satellite_receive_ecef_m.x()),
            safe_float(g.satellite_receive_ecef_m.y()),
            safe_float(g.satellite_receive_ecef_m.z())
        })},
        {"satellite_clock_s", safe_float(g.satellite_clock_s)},
        {"transmit_time", {
            {"gps_seconds", g.transmit_time.seconds()},
            {"nanoseconds", g.transmit_time.nanoseconds()},
            {"week", tx_week.week},
            {"tow_s", safe_float(tx_tow_s)}
        }},
        {"ephemeris_id", g.ephemeris_id}
    };
  }

  nlohmann::json quality_obj = nlohmann::json::object();
  for (const auto& [sat, q] : prep.quality_assessments) {
    quality_obj[sat_to_string(sat)] = nlohmann::json{
        {"passed", q.passed},
        {"primary_rejection", models::to_string(q.primary_rejection)},
        {"first", {
            {"passed", q.first.passed},
            {"rejection", models::to_string(q.first.rejection)},
            {"elevation_deg", safe_float(q.first.elevation_deg)},
            {"cn0_dbhz", safe_float(q.first.cn0_dbhz)}
        }},
        {"second", {
            {"passed", q.second.passed},
            {"rejection", models::to_string(q.second.rejection)},
            {"elevation_deg", safe_float(q.second.elevation_deg)},
            {"cn0_dbhz", safe_float(q.second.cn0_dbhz)}
        }}
    };
  }

  nlohmann::json spp_audit_obj = nlohmann::json::object();
  for (const auto& [sat, audit] : prep.spp_satellite_audit) {
    spp_audit_obj[sat_to_string(sat)] = nlohmann::json{
        {"orbit", orbit_name(audit.orbit)},
        {"observation_model", audit.observation_model},
        {"broadcast_accuracy_m", safe_float(audit.broadcast_accuracy_m)},
        {"code_variance_m2", safe_float(audit.code_variance_m2)},
        {"residual_m", safe_float(audit.residual_m)},
        {"normalized_residual", safe_float(audit.normalized_residual)}};
  }

  nlohmann::json pos_json = nullptr;
  if (prep.spp_solution.status == estimation::SolutionStatus::Spp &&
      prep.spp_solution.position_ecef_m.has_value()) {
    const auto& pos = *prep.spp_solution.position_ecef_m;
    if (pos.allFinite()) {
      pos_json = nlohmann::json::array({
          safe_float(pos.x()),
          safe_float(pos.y()),
          safe_float(pos.z())
      });
    }
  }

  const auto gps_week = prep.time.to_gps_week();
  const double tow_s = static_cast<double>(gps_week.seconds_of_week) +
                       static_cast<double>(gps_week.nanoseconds) * 1e-9;
  nlohmann::json completion_json = nullptr;
  if (prep.raw_epoch) {
    completion_json = {
        {"generation", prep.raw_epoch->completion.generation},
        {"sequence", prep.raw_epoch->completion.sequence},
        {"arrival_ns", prep.raw_epoch->completion.arrival_ns}
    };
  }

  return nlohmann::json{
      {"station_id", prep.station_id.source},
      {"role", prep.station_id.role == decode::StationRole::Base ? "base" : "rover"},
      {"time", {
          {"gps_seconds", prep.time.seconds()},
          {"nanoseconds", prep.time.nanoseconds()},
          {"week", gps_week.week},
          {"tow_s", safe_float(tow_s)}
      }},
      {"completion", completion_json},
      {"spp_status", estimation::to_string(prep.spp_solution.status)},
      {"spp_reasons", spp_reasons_arr},
      {"position_ecef_m", pos_json},
      {"clock_bias_m", safe_float(prep.clock_bias_m())},
      {"clock_bias_s", safe_float(prep.clock_bias_s())},
      {"isb_m", safe_float(prep.isb_m())},
      {"isb_s", safe_float(prep.isb_s())},
      {"system_clock_biases_m", prep.spp_solution.system_clock_biases_m},
      {"used_satellites", used_arr},
      {"rejected_satellites", rej_arr},
      {"rejection_reasons", reasons_obj},
      {"geometry", geom_obj},
      {"quality_assessments", quality_obj},
      {"spp_satellite_audit", spp_audit_obj}
  };
}

}  // namespace

void PreparationWriter::open_staged_file(StagedFile& file,
                                         const std::optional<std::string>& path,
                                         bool overwrite,
                                         const char* description,
                                         const char* suffix) {
  if (!path.has_value() || path->empty()) return;
  file.target_path = *path;
  file.description = description;

  std::error_code ec;
  if (std::filesystem::exists(file.target_path, ec) && !overwrite) {
    throw std::runtime_error(std::string("Preparation ") + description +
                             " file already exists and overwrite is false: " + file.target_path.string());
  }

  if (file.target_path.has_parent_path()) {
    std::filesystem::create_directories(file.target_path.parent_path(), ec);
  }

  file.temp_path = file.target_path.string() + ".tmp." +
                   std::to_string(reinterpret_cast<std::uintptr_t>(this)) + "." + suffix;
  file.stream.open(file.temp_path, std::ios::out | std::ios::trunc);
  if (!file.stream.is_open()) {
    throw std::runtime_error(std::string("Failed to open temporary ") + description +
                             " file for writing: " + file.temp_path.string());
  }
  file.is_active = true;
}

PreparationWriter::PreparationWriter(const engine::PreparationOutputConfig& config)
    : config_(config) {
  try {
    open_staged_file(base_obs_, config_.base_observations_file, config_.overwrite, "base observations", "base_obs");
    open_staged_file(rover_obs_, config_.rover_observations_file, config_.overwrite, "rover observations", "rover_obs");
    open_staged_file(prepared_, config_.prepared_epochs_file, config_.overwrite, "prepared epochs", "prepared");
    open_staged_file(summary_, config_.summary_file, config_.overwrite, "summary", "summary");
  } catch (...) {
    auto cleanup = [](StagedFile& f) {
      if (f.stream.is_open()) f.stream.close();
      if (!f.temp_path.empty()) {
        std::error_code ec;
        std::filesystem::remove(f.temp_path, ec);
      }
    };
    cleanup(base_obs_);
    cleanup(rover_obs_);
    cleanup(prepared_);
    cleanup(summary_);
    throw;
  }
}

PreparationWriter::~PreparationWriter() {
  if (!finalized_) {
    std::vector<StagedFile*> files = {&base_obs_, &rover_obs_, &prepared_, &summary_};
    for (auto* f : files) {
      if (f->stream.is_open()) {
        f->stream.close();
      }
      if (!failed_ && !f->temp_path.empty()) {
        std::error_code ec;
        std::filesystem::remove(f->temp_path, ec);
      }
    }
  }
}

PreparationWriter::PreparationWriter(PreparationWriter&& other) noexcept
    : config_(std::move(other.config_)),
      base_obs_(std::move(other.base_obs_)),
      rover_obs_(std::move(other.rover_obs_)),
      prepared_(std::move(other.prepared_)),
      summary_(std::move(other.summary_)),
      finalized_(other.finalized_),
      failed_(other.failed_) {
  other.finalized_ = true;
}

PreparationWriter& PreparationWriter::operator=(PreparationWriter&& other) noexcept {
  if (this != &other) {
    if (!finalized_) {
      std::vector<StagedFile*> files = {&base_obs_, &rover_obs_, &prepared_, &summary_};
      for (auto* f : files) {
        if (f->stream.is_open()) {
          f->stream.close();
        }
        if (!failed_ && !f->temp_path.empty()) {
          std::error_code ec;
          std::filesystem::remove(f->temp_path, ec);
        }
      }
    }
    config_ = std::move(other.config_);
    base_obs_ = std::move(other.base_obs_);
    rover_obs_ = std::move(other.rover_obs_);
    prepared_ = std::move(other.prepared_);
    summary_ = std::move(other.summary_);
    finalized_ = other.finalized_;
    failed_ = other.failed_;
    other.finalized_ = true;
  }
  return *this;
}

void PreparationWriter::write_base_observation(const decode::MeasurementEpoch& epoch) {
  if (base_obs_.is_active && base_obs_.stream.is_open()) {
    const auto j = serialize_observation(epoch, config_.schema_version, "base");
    base_obs_.stream << j.dump() << '\n';
    if (!base_obs_.stream.good()) {
      failed_ = true;
      throw std::runtime_error("I/O error writing base observation to: " + base_obs_.temp_path.string());
    }
  }
}

void PreparationWriter::write_rover_observation(const decode::MeasurementEpoch& epoch) {
  if (rover_obs_.is_active && rover_obs_.stream.is_open()) {
    const auto j = serialize_observation(epoch, config_.schema_version, "rover");
    rover_obs_.stream << j.dump() << '\n';
    if (!rover_obs_.stream.good()) {
      failed_ = true;
      throw std::runtime_error("I/O error writing rover observation to: " + rover_obs_.temp_path.string());
    }
  }
}

void PreparationWriter::write_prepared_epoch(
    const engine::PreparedEpoch& prepared, std::size_t epoch_index,
    const std::optional<engine::MatrixAuditSnapshot>& matrix_audit) {
  // PreparedEpoch 以固定 schema 写成单行 JSON；所有可选数值统一经 finite/null 规则序列化。
  if (!prepared_.is_active || !prepared_.stream.is_open()) return;

  const auto gps_week = prepared.rover.time.to_gps_week();
  const double tow_s = static_cast<double>(gps_week.seconds_of_week) +
                       static_cast<double>(gps_week.nanoseconds) * 1e-9;

  nlohmann::json common_sats = nlohmann::json::array();
  for (const auto& sat : prepared.common_satellites) {
    common_sats.push_back(sat_to_string(sat));
  }

  nlohmann::json common_sigs = nlohmann::json::array();
  for (const auto& sig : prepared.common_signals) {
    common_sigs.push_back(full_signal_name(sig));
  }

  nlohmann::json code_sats = nlohmann::json::array();
  for (const auto& sat : prepared.code_available_satellites) {
    code_sats.push_back(sat_to_string(sat));
  }

  nlohmann::json carrier_sats = nlohmann::json::array();
  for (const auto& sat : prepared.carrier_available_satellites) {
    carrier_sats.push_back(sat_to_string(sat));
  }

  nlohmann::json eph_ids = nlohmann::json::object();
  for (const auto& [sat, eid] : prepared.ephemeris_ids) {
    eph_ids[sat_to_string(sat)] = eid;
  }

  nlohmann::json reasons_arr = nlohmann::json::array();
  for (const auto& r : prepared.reasons) {
    reasons_arr.push_back(estimation::to_string(r));
  }

  const auto base_gps_week = prepared.base.time.to_gps_week();
  const double base_tow_s = static_cast<double>(base_gps_week.seconds_of_week) +
                            static_cast<double>(base_gps_week.nanoseconds) * 1e-9;

  nlohmann::json common_sat_sigs = nlohmann::json::object();
  for (const auto& [sat, sigs] : prepared.common_satellite_signals) {
    nlohmann::json sarr = nlohmann::json::array();
    for (const auto& sig : sigs) {
      sarr.push_back(full_signal_name(sig));
    }
    common_sat_sigs[sat_to_string(sat)] = sarr;
  }

  nlohmann::json line = {
      {"schema_version", config_.schema_version},
      {"kind", "prepared_epoch"},
      {"index", epoch_index},
      {"status", engine::to_string(prepared.status)},
      {"time", {
          {"gps_seconds", prepared.rover.time.seconds()},
          {"nanoseconds", prepared.rover.time.nanoseconds()},
          {"week", gps_week.week},
          {"tow_s", safe_float(tow_s)},
          {"base_gps_seconds", prepared.base.time.seconds()},
          {"base_nanoseconds", prepared.base.time.nanoseconds()},
          {"base_week", base_gps_week.week},
          {"base_tow_s", safe_float(base_tow_s)}
      }},
      {"sync", {
          {"rover_minus_base_ns", prepared.rover_minus_base_ns},
          {"waited_ns", prepared.waited_ns},
          {"base_generation", prepared.base.raw_epoch ? nlohmann::json(prepared.base.raw_epoch->completion.generation) : nullptr},
          {"rover_generation", prepared.rover.raw_epoch ? nlohmann::json(prepared.rover.raw_epoch->completion.generation) : nullptr}
      }},
      {"base", serialize_station_preparation(prepared.base)},
      {"rover", serialize_station_preparation(prepared.rover)},
      {"common", {
          {"satellites", common_sats},
          {"signals", common_sigs},
          {"common_satellite_signals", common_sat_sigs},
          {"code_available_satellites", code_sats},
          {"carrier_available_satellites", carrier_sats},
          {"ephemeris_ids", eph_ids},
          {"common_ephemeris_ids", eph_ids}
      }},
      {"reasons", reasons_arr}
  };

  if (matrix_audit.has_value()) {
    line["dd_matrix_audit"] = serialize_matrix_audit(
        *matrix_audit, config_.matrix_audit_satellites);
  }

  prepared_.stream << line.dump() << '\n';
  if (!prepared_.stream.good()) {
    failed_ = true;
    throw std::runtime_error("I/O error writing prepared epoch to: " + prepared_.temp_path.string());
  }
}

void PreparationWriter::write_summary(const PreparationSummary& summary) {
  if (summary_.is_active && summary_.stream.is_open()) {
    nlohmann::json j = {
        {"schema_version", config_.schema_version},
        {"status", summary.status},
        {"total_base_epochs_read", summary.total_base_epochs_read},
        {"total_rover_epochs_read", summary.total_rover_epochs_read},
        {"paired_epochs", summary.paired_epochs},
        {"unpaired_epochs", summary.unpaired_epochs},
        {"unpaired_rover_epochs", summary.unpaired_epochs},
        {"unpaired_base_epochs", summary.unpaired_base_epochs},
        {"dual_spp_success_count", summary.dual_spp_success_count},
        {"common_satellites_distribution", summary.common_satellites_distribution},
        {"output_files", summary.output_files}
    };
    if (!summary.config_digest.empty()) {
      j["config_digest"] = summary.config_digest;
    }
    if (!summary.rover_data_kind.empty()) {
      j["rover_data_kind"] = summary.rover_data_kind;
    }
    if (!summary.base_data_kind.empty()) {
      j["base_data_kind"] = summary.base_data_kind;
    }
    j["sync_statistics"] = {
        {"rover_read_count", summary.sync_stats.rover_read_count},
        {"rover_paired_count", summary.sync_stats.rover_paired_count},
        {"rover_unpaired_count", summary.sync_stats.rover_unpaired_count},
        {"rover_duplicate_count", summary.sync_stats.rover_duplicate_count},
        {"rover_conflict_count", summary.sync_stats.rover_conflict_count},
        {"rover_evicted_count", summary.sync_stats.rover_evicted_count},
        {"rover_conserved", summary.sync_stats.rover_conserved()},
        {"base_read_count", summary.sync_stats.base_read_count},
        {"base_paired_count", summary.sync_stats.base_paired_count},
        {"base_unpaired_count", summary.sync_stats.base_unpaired_count},
        {"base_duplicate_count", summary.sync_stats.base_duplicate_count},
        {"base_conflict_count", summary.sync_stats.base_conflict_count},
        {"base_evicted_count", summary.sync_stats.base_evicted_count},
        {"base_conserved", summary.sync_stats.base_conserved()}
    };
    j["sync_stats"] = j["sync_statistics"];
    summary_.stream << j.dump(2) << '\n';
    if (!summary_.stream.good()) {
      failed_ = true;
      throw std::runtime_error("I/O error writing preparation summary to: " + summary_.temp_path.string());
    }
  }
}

void PreparationWriter::flush() {
  std::vector<StagedFile*> files = {&base_obs_, &rover_obs_, &prepared_, &summary_};
  for (auto* f : files) {
    if (f->is_active && f->stream.is_open()) {
      f->stream.flush();
      if (!f->stream.good()) {
        failed_ = true;
        throw std::runtime_error("Failed flushing temporary preparation file: " + f->temp_path.string());
      }
    }
  }
}

void PreparationWriter::finalize() {
  // 事务提交分两步：先关闭全部暂存流，再逐个备份旧目标并改名提交；中途失败时逆序恢复。
  if (finalized_) return;

  std::vector<StagedFile*> files = {&base_obs_, &rover_obs_, &prepared_, &summary_};

  // 1. 逐步冲刷并关闭所有活跃临时流
  for (auto* f : files) {
    if (f->is_active && f->stream.is_open()) {
      f->stream.flush();
      if (!f->stream.good()) {
        f->stream.close();
        failed_ = true;
        throw std::runtime_error("Failed flushing temporary " + f->description +
                                 " file: " + f->temp_path.string() +
                                 ". Temporary file preserved at: " + f->temp_path.string());
      }
      f->stream.close();
      if (!f->stream) {
        failed_ = true;
        throw std::runtime_error("Failed closing temporary " + f->description +
                                 " file: " + f->temp_path.string() +
                                 ". Temporary file preserved at: " + f->temp_path.string());
      }
    }
  }

  // 2. 事务化原子替换与全量回滚协议
  struct BackupRecord {
    std::filesystem::path target;
    std::filesystem::path backup;
    bool had_existing = false;
  };
  std::vector<BackupRecord> backups;
  std::vector<std::pair<std::filesystem::path, std::filesystem::path>> renames;

  std::error_code ec;
  try {
    for (auto* f : files) {
      if (!f->is_active || f->temp_path.empty()) continue;
      BackupRecord rec;
      rec.target = f->target_path;
      rec.had_existing = std::filesystem::exists(f->target_path, ec);
      if (rec.had_existing) {
        rec.backup = f->target_path.string() + ".bak." +
                     std::to_string(reinterpret_cast<std::uintptr_t>(this)) + "." + f->description;
        std::filesystem::remove(rec.backup, ec);
        std::filesystem::rename(rec.target, rec.backup, ec);
        if (ec) {
          failed_ = true;
          throw std::runtime_error("Failed backing up existing " + f->description + " file: " +
                                   rec.target.string() + " (" + ec.message() + ")");
        }
      }
      backups.push_back(rec);
      renames.emplace_back(f->temp_path, f->target_path);
    }

    std::size_t done_count = 0;
    for (const auto& [temp, target] : renames) {
      std::filesystem::rename(temp, target, ec);
      if (ec) {
        failed_ = true;
        for (std::size_t i = 0; i < done_count; ++i) {
          std::error_code r_ec;
          std::filesystem::rename(renames[i].second, renames[i].first, r_ec);
        }
        for (const auto& b : backups) {
          if (b.had_existing) {
            std::error_code r_ec;
            std::filesystem::rename(b.backup, b.target, r_ec);
          }
        }
        throw std::runtime_error("Failed committing temporary file " + temp.string() + " to " +
                                 target.string() + " (" + ec.message() + "). All files rolled back.");
      }
      ++done_count;
    }

    for (const auto& b : backups) {
      if (b.had_existing) {
        std::filesystem::remove(b.backup, ec);
      }
    }
    finalized_ = true;
  } catch (...) {
    failed_ = true;
    for (const auto& b : backups) {
      if (b.had_existing && std::filesystem::exists(b.backup, ec) && !std::filesystem::exists(b.target, ec)) {
        std::error_code r_ec;
        std::filesystem::rename(b.backup, b.target, r_ec);
      }
    }
    throw;
  }
}

void PreparationWriter::close() {
  finalize();
}

std::filesystem::path PreparationWriter::temp_summary_path() const noexcept {
  return summary_.temp_path;
}

std::filesystem::path PreparationWriter::temp_prepared_path() const noexcept {
  return prepared_.temp_path;
}

}  // namespace rtk::io
