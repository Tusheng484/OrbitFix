#pragma once
#include "rtk/estimation/solution.hpp"
#include <nlohmann/json.hpp>
#include <optional>
#include <ostream>
#include <string>
#include <cstddef>
#include <filesystem>
#include <functional>

namespace rtk::engine {
enum class EventOutput { None, Jsonl };
struct SolveOutputOptions {
  std::optional<bool> console_output_override;
  EventOutput events = EventOutput::None;
  std::optional<std::filesystem::path> stop_file;
  std::function<bool()> stop_requested;
};
/// 人读信息可降级；机器事件失败必须终止求解。
class SolveReporter {
 public:
  SolveReporter(bool console_output, EventOutput events, std::ostream& human, std::ostream& machine);
  void started(const std::string& config_digest);
  void phase(const std::string& name);
  void transport(const nlohmann::json& status);
  void solution(std::size_t seq, const estimation::Solution& solution);
  void completed(const nlohmann::json& summary);
  void failed(const std::string& message) noexcept;
  [[nodiscard]] nlohmann::json runtime_output() const;
 private:
  void event(const char* type, nlohmann::json payload);
  void human_line(const std::string& line) noexcept;
  bool console_output_;
  bool human_enabled_;
  EventOutput events_;
  std::ostream& human_;
  std::ostream& machine_;
};
}
