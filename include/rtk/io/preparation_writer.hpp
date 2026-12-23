#pragma once

#include "rtk/decode/observation.hpp"
#include "rtk/engine/prepared_epoch.hpp"
#include "rtk/engine/epoch_processor.hpp"
#include "rtk/engine/solve_config.hpp"

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rtk/sync/epoch_pairer.hpp"

namespace rtk::io {

struct PreparationSummary {
  std::string status = "completed";
  std::size_t total_base_epochs_read = 0;
  std::size_t total_rover_epochs_read = 0;
  std::size_t paired_epochs = 0;
  std::size_t unpaired_epochs = 0;
  std::size_t unpaired_base_epochs = 0;
  std::size_t dual_spp_success_count = 0;
  std::map<std::string, std::size_t> common_satellites_distribution;
  std::map<std::string, std::string> output_files;
  sync::SyncStatistics sync_stats;
  std::string config_digest;
  std::string rover_data_kind;
  std::string base_data_kind;
};

/**
 * 流式任务 1 准备态导出器。
 * 遵循 schema_version="1.0.0"，严禁 NaN（缺失或非有限值写 null）。
 * 采用临时暂存文件写入与原子/安全替换提交协议，写失败不留 completed 标识，默认防覆盖。
 */
class PreparationWriter {
 public:
  /// 创建准备态各输出的暂存文件；提交前不会覆盖现有目标文件。
  explicit PreparationWriter(const engine::PreparationOutputConfig& config);
  ~PreparationWriter();

  PreparationWriter(const PreparationWriter&) = delete;
  PreparationWriter& operator=(const PreparationWriter&) = delete;
  PreparationWriter(PreparationWriter&&) noexcept;
  PreparationWriter& operator=(PreparationWriter&&) noexcept;

  /// 追加基站观测 JSONL；非有限数值写为 null。
  void write_base_observation(const decode::MeasurementEpoch& epoch);
  /// 追加流动站观测 JSONL。
  void write_rover_observation(const decode::MeasurementEpoch& epoch);
  /// 追加 PreparedEpoch 审计快照及其索引。
  void write_prepared_epoch(const engine::PreparedEpoch& prepared, std::size_t epoch_index,
                            const std::optional<engine::MatrixAuditSnapshot>& matrix_audit = std::nullopt);
  /// 写入汇总对象；应在所有流式记录之后调用。
  void write_summary(const PreparationSummary& summary);

  void flush();
  /// 刷新所有暂存文件并安全替换目标；任一文件失败时回滚已完成替换。
  void finalize();
  void close();

  [[nodiscard]] bool is_finalized() const noexcept { return finalized_; }
  [[nodiscard]] const engine::PreparationOutputConfig& config() const noexcept {
    return config_;
  }

  [[nodiscard]] std::filesystem::path temp_summary_path() const noexcept;
  [[nodiscard]] std::filesystem::path temp_prepared_path() const noexcept;

 private:
  struct StagedFile {
    std::filesystem::path target_path;
    std::filesystem::path temp_path;
    std::ofstream stream;
    std::string description;
    bool is_active = false;
  };

  engine::PreparationOutputConfig config_;
  StagedFile base_obs_;
  StagedFile rover_obs_;
  StagedFile prepared_;
  StagedFile summary_;
  bool finalized_ = false;
  bool failed_ = false;

  void open_staged_file(StagedFile& file,
                        const std::optional<std::string>& path,
                        bool overwrite,
                        const char* description,
                        const char* suffix);
};

}  // namespace rtk::io
