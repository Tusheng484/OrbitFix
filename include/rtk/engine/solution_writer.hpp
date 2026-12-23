#pragma once

#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/solution.hpp"

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

namespace rtk::engine {

/// 正式 JSONL 文件和实时事件共用完整解对象，保持数值精度。
nlohmann::json solution_to_json(const estimation::Solution& solution);

class SolutionWriter {
 public:
  /// 打开输出暂存文件并写入 CSV 表头（JSONL 不需要表头）。
  explicit SolutionWriter(const OutputConfig& config);
  ~SolutionWriter();

  SolutionWriter(const SolutionWriter&) = delete;
  SolutionWriter& operator=(const SolutionWriter&) = delete;
  SolutionWriter(SolutionWriter&&) noexcept;
  SolutionWriter& operator=(SolutionWriter&&) noexcept;

  /// 写入一个完整解；缺失或非有限数值按格式输出为空/null。
  void write(const estimation::Solution& solution);
  void write_json(const nlohmann::json& record);
  /// 刷新 C++ 输出流、关闭暂存文件并以安全替换协议提交到 target_path。
  void finalize();
  /// finalize 的语义别名，便于调用方按 RAII 生命周期关闭。
  void close();

  [[nodiscard]] bool is_finalized() const noexcept { return closed_; }
  [[nodiscard]] const std::filesystem::path& target_path() const noexcept { return target_path_; }
  [[nodiscard]] const std::filesystem::path& temp_path() const noexcept { return temp_path_; }

 private:
  OutputConfig config_;
  std::filesystem::path target_path_;
  std::filesystem::path temp_path_;
  std::ofstream stream_;
  bool closed_ = false;
  bool failed_ = false;
  std::size_t count_ = 0;
};

}  // namespace rtk::engine
