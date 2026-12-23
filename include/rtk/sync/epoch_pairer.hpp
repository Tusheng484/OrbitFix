#pragma once

#include "rtk/decode/observation.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/estimation/solution.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <variant>
#include <vector>

namespace rtk::sync {

struct EpochPair {
  std::shared_ptr<const decode::MeasurementEpoch> base;  // 被消费的基站历元
  std::shared_ptr<const decode::MeasurementEpoch> rover; // 定案的流动站历元
  std::int64_t rover_minus_base_ns = 0; // rover.time - base.time，ns，可为负
  std::uint64_t waited_ns = 0;           // 从流动站到达至定案的到达时间，ns
};

struct Unpaired {
  std::shared_ptr<const decode::MeasurementEpoch> rover;
  estimation::Reason reason = estimation::Reason::PairTimeout;
};

struct UnpairedBase {
  std::shared_ptr<const decode::MeasurementEpoch> base;
  estimation::Reason reason = estimation::Reason::PairTimeout;
};

using PairOutcome = std::variant<EpochPair, Unpaired, UnpairedBase>;

struct SyncStatistics {
  std::size_t rover_read_count = 0;
  std::size_t rover_duplicate_count = 0;
  std::size_t rover_conflict_count = 0;
  std::size_t rover_paired_count = 0;
  std::size_t rover_unpaired_count = 0;
  std::size_t rover_evicted_count = 0;

  std::size_t base_read_count = 0;
  std::size_t base_duplicate_count = 0;
  std::size_t base_conflict_count = 0;
  std::size_t base_paired_count = 0;
  std::size_t base_unpaired_count = 0;
  std::size_t base_evicted_count = 0;

  /// 检查所有进入的流动站记录是否已归入配对、未配对、重复、冲突或驱逐之一。
  [[nodiscard]] bool rover_conserved() const noexcept {
    return rover_read_count == (rover_paired_count + rover_unpaired_count +
                                rover_duplicate_count + rover_conflict_count + rover_evicted_count);
  }

  /// 检查所有进入的基站记录是否已归入配对、未配对、重复、冲突或驱逐之一。
  [[nodiscard]] bool base_conserved() const noexcept {
    return base_read_count == (base_paired_count + base_unpaired_count +
                               base_duplicate_count + base_conflict_count + base_evicted_count);
  }
};

/**
 * 确定性双站历元配对器 (Deterministic EpochPairer)。
 *
 * 1. 使用完整 GPST 整数纳秒差比较历元时刻，门限为 abs(dt) <= tolerance_ns（默认 100,000 ns）。
 * 2. 截止语义：流动站到达后最多等待 wait_timeout_s (默认 2.0 s)，到达截止时刻定案；
 *    定案时按流动站 GPST 与稳定序列号顺序处理，输出有序且确定。
 * 3. 基准站候选：在未消费的候选中选 abs(dt) 最小者，同差按稳定来源序号；消费后不复用。
 * 4. 去重与冲突：相同身份/时刻/内容重复输入自动去重；同身份/时刻内容不一致视为冲突，隔离并报告 Conflict。
 * 5. 缓存与驱逐：每源最大缓存 max_epochs (默认 1000 历元)，最大到达年龄 max_age_s (默认 30 s)；
 *    超限驱逐报告 BufferEvicted。
 * 6. generation 变更：来源 generation 变化切断对应来源的待配对历史并报告 Reset。
 */
class EpochPairer {
 public:
  explicit EpochPairer(const engine::SolveConfig& config);

  /**
   * 推入新观测历元。
   * arrival_ns 必须单调递增，回退抛出 std::invalid_argument。
   * 返回达到截止时刻或被驱逐的定案事件。
   */
  std::vector<PairOutcome> push(
      std::shared_ptr<const decode::MeasurementEpoch> epoch,
      std::uint64_t arrival_ns);

  /**
   * 推进当前到达时间至 now_ns，定案已达截止时刻
   * (arrival_ns + wait_timeout_ns <= now_ns) 的历元；now_ns 回退时抛出异常。
   */
  std::vector<PairOutcome> advance(std::uint64_t now_ns);

  /**
   * 输入流结束，将队列中所有未定案流动站与基站定案。
   */
  std::vector<PairOutcome> finish(std::uint64_t now_ns);

  [[nodiscard]] const SyncStatistics& statistics() const noexcept { return stats_; }
  [[nodiscard]] const SyncStatistics& sync_statistics() const noexcept { return stats_; }

 private:
  struct RoverEntry {
    std::shared_ptr<const decode::MeasurementEpoch> epoch;
    std::uint64_t arrival_ns = 0;
    std::uint64_t deadline_ns = 0;
    bool is_conflict = false;
  };

  struct BaseEntry {
    std::shared_ptr<const decode::MeasurementEpoch> epoch;
    std::uint64_t arrival_ns = 0;
    bool consumed = false;
    bool is_conflict = false;
  };

  std::vector<PairOutcome> process_ready_rovers(std::uint64_t now_ns, bool force_all);
  void prune_history(std::uint64_t now_ns);

  engine::SyncConfig sync_cfg_;
  std::uint64_t wait_timeout_ns_ = 2'000'000'000ULL;
  std::uint64_t max_age_ns_ = 30'000'000'000ULL;
  std::uint64_t last_arrival_ns_ = 0;
  bool has_arrival_ = false;

  std::optional<std::uint64_t> current_rover_generation_;
  std::optional<std::uint64_t> current_base_generation_;

  std::deque<RoverEntry> rover_queue_;
  std::deque<BaseEntry> base_queue_;

  // 用于去重与冲突检测的有界索引：(role, source, generation, time)
  // -> 首次记录、首次到达时间及冲突标志；只保留 max_history_records_ 条。
  struct HistoryRecord {
    std::shared_ptr<const decode::MeasurementEpoch> epoch;
    std::uint64_t arrival_ns;
    bool is_conflict;
  };
  using HistoryKey = std::tuple<decode::StationRole, std::string, std::uint64_t, core::GnssTime>;
  std::map<HistoryKey, HistoryRecord> history_records_;
  std::size_t max_history_records_ = 4000;
  SyncStatistics stats_;
};

}  // namespace rtk::sync
