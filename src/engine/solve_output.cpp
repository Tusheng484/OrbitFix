#include "rtk/engine/solve_output.hpp"
#include "rtk/engine/solution_writer.hpp"
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <locale>

namespace rtk::engine {
namespace {
std::string escape_line(const std::string& input) {
  std::string result;
  for (const unsigned char c : input) {
    if (c == '\n') result += "\\n";
    else if (c == '\r') result += "\\r";
    else if (c == '\t') result += "\\t";
    else if (c < 32 || c == 127) {
      const char* hex = "0123456789abcdef";
      result += "\\x"; result += hex[c >> 4]; result += hex[c & 15];
    } else result += static_cast<char>(c);
  }
  return result;
}
void metric(std::ostream& out, const std::optional<double>& value, int precision) {
  if (value && std::isfinite(*value)) out << std::fixed << std::setprecision(precision) << *value;
  else out << '-';
}
}
SolveReporter::SolveReporter(bool console_output, EventOutput events, std::ostream& human, std::ostream& machine)
    : console_output_(console_output), human_enabled_(console_output), events_(events), human_(human), machine_(machine) {}
nlohmann::json SolveReporter::runtime_output() const {
  return {{"console_output", console_output_}, {"events", events_ == EventOutput::Jsonl ? "jsonl" : "none"}};
}
void SolveReporter::human_line(const std::string& line) noexcept {
  if (!human_enabled_) return;
  try { human_ << line << '\n'; human_.flush(); if (!human_) human_enabled_ = false; }
  catch (...) { human_enabled_ = false; }
}
void SolveReporter::event(const char* type, nlohmann::json payload) {
  if (events_ == EventOutput::None) return;
  payload["schema"] = "rtk.solve.events"; payload["version"] = 1; payload["type"] = type;
  machine_ << payload.dump() << '\n'; machine_.flush();
  if (!machine_) throw std::runtime_error("Machine event output write/flush failed");
}
void SolveReporter::started(const std::string& config_digest) {
  event("started", {{"config_digest", config_digest}, {"runtime_output", runtime_output()}});
}
void SolveReporter::phase(const std::string& name) {
  human_line("[stage] " + escape_line(name)); event("phase", {{"phase", name}});
}
void SolveReporter::transport(const nlohmann::json& status) {
  if (status.at("state") != "receiving") {
    human_line("[tcp] " + status.at("station").get<std::string>() + " " + status.at("state").get<std::string>());
  }
  event("transport", status);
}
void SolveReporter::solution(std::size_t seq, const estimation::Solution& sol) {
  if (human_enabled_) {
    std::ostringstream line; line.imbue(std::locale::classic());
    line << "[solution] epoch=" << seq << " GPST=" << sol.time.seconds() << '.'
         << std::setfill('0') << std::setw(9) << sol.time.nanoseconds()
         << " status=" << estimation::to_string(sol.status) << " ECEF_m=";
    if (sol.position_ecef_m && sol.position_ecef_m->allFinite()) {
      line << '(' << std::fixed << std::setprecision(4) << sol.position_ecef_m->x() << ','
           << sol.position_ecef_m->y() << ',' << sol.position_ecef_m->z() << ')';
    } else line << '-';
    line << " ratio="; metric(line, sol.ratio, 2);
    line << " code_rms_m="; metric(line, sol.fit.code_rms_m, 4);
    line << " phase_rms_m="; metric(line, sol.fit.phase_rms_m, 6);
    line << " fix_reason=" << (sol.fix_reason.empty() ? "-" : escape_line(sol.fix_reason));
    human_line(line.str());
  }
  if (events_ == EventOutput::Jsonl) event("solution", {{"seq", seq}, {"solution", solution_to_json(sol)}});
}
void SolveReporter::completed(const nlohmann::json& summary) {
  if (events_ == EventOutput::Jsonl) event("completed", {{"summary", summary}});
  else {
    machine_ << summary.dump(2) << '\n'; machine_.flush();
    if (!machine_) throw std::runtime_error("Summary output write/flush failed");
  }
}
void SolveReporter::failed(const std::string& message) noexcept {
  if (!machine_) return;
  try { event("error", {{"message", message}}); } catch (...) {}
}
}
