#include "rtk/sync/epoch_pairer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rtk::sync {

namespace {

int64_t compute_dt_ns(const core::GnssTime& rover_time,
                      const core::GnssTime& base_time) noexcept {
  // 秒差超出 +/-100 s 时返回带符号的饱和值，仅在小时间窗内精确转换纳秒。
  // 此处仍先做 int64_t 秒差减法，要求输入秒差本身可表示。
  const int64_t ds = rover_time.seconds() - base_time.seconds();
  const int64_t dns = static_cast<int64_t>(rover_time.nanoseconds()) -
                      static_cast<int64_t>(base_time.nanoseconds());
  if (ds > 100) return 1'000'000'000'000LL;
  if (ds < -100) return -1'000'000'000'000LL;
  return ds * 1'000'000'000LL + dns;
}

bool is_same_content(const decode::MeasurementEpoch& a,
                     const decode::MeasurementEpoch& b) noexcept {
  // 去重比较覆盖会影响质量弧的字段；completion 序号等到达元数据不参与内容身份。
  if (a.time != b.time) return false;
  if (a.station.role != b.station.role || a.station.source != b.station.source) {
    return false;
  }
  if (a.receiver_reset != b.receiver_reset) return false;
  if (a.receiver_time_status != b.receiver_time_status) return false;
  if (a.signals.size() != b.signals.size()) return false;

  for (std::size_t i = 0; i < a.signals.size(); ++i) {
    const auto& s1 = a.signals[i];
    const auto& s2 = b.signals[i];
    if (s1.satellite != s2.satellite) return false;
    if (s1.signal != s2.signal) return false;
    if (s1.pseudorange_m != s2.pseudorange_m) return false;
    if (s1.phase_cycles != s2.phase_cycles) return false;
    if (s1.raw_phase_cycles != s2.raw_phase_cycles) return false;
    if (s1.doppler_hz != s2.doppler_hz) return false;
    if (s1.cn0_dbhz != s2.cn0_dbhz) return false;
    if (s1.loss_of_lock != s2.loss_of_lock) return false;
    if (s1.half_cycle_ambiguous != s2.half_cycle_ambiguous) return false;
    if (s1.rinex_lli != s2.rinex_lli) return false;
    if (s1.tracking.lock_seconds != s2.tracking.lock_seconds) return false;
    if (s1.tracking.code_locked != s2.tracking.code_locked) return false;
    if (s1.tracking.phase_locked != s2.tracking.phase_locked) return false;
  }
  return true;
}

}  // namespace

EpochPairer::EpochPairer(const engine::SolveConfig& config)
    : sync_cfg_(config.sync) {
  if (std::isnan(sync_cfg_.wait_timeout_s) || sync_cfg_.wait_timeout_s < 0.0 ||
      sync_cfg_.wait_timeout_s > 86400.0) {
    throw std::invalid_argument("EpochPairer: invalid wait_timeout_s");
  }
  if (std::isnan(sync_cfg_.max_age_s) || sync_cfg_.max_age_s < 0.0 ||
      sync_cfg_.max_age_s > 86400.0) {
    throw std::invalid_argument("EpochPairer: invalid max_age_s");
  }
  wait_timeout_ns_ = static_cast<std::uint64_t>(sync_cfg_.wait_timeout_s * 1.0e9);
  max_age_ns_ = static_cast<std::uint64_t>(sync_cfg_.max_age_s * 1.0e9);
  max_history_records_ = std::max<std::size_t>(sync_cfg_.max_epochs * 4, 100);
}

std::vector<PairOutcome> EpochPairer::push(
    std::shared_ptr<const decode::MeasurementEpoch> epoch,
    std::uint64_t arrival_ns) {
  if (!epoch) {
    throw std::invalid_argument("EpochPairer: null epoch pointer");
  }
  if (has_arrival_ && arrival_ns < last_arrival_ns_) {
    throw std::invalid_argument("EpochPairer: arrival clock moved backwards");
  }
  has_arrival_ = true;
  last_arrival_ns_ = arrival_ns;

  std::vector<PairOutcome> outcomes;

  if (epoch->station.role == decode::StationRole::Rover) {
    ++stats_.rover_read_count;
  } else {
    ++stats_.base_read_count;
  }

  // 1. generation 变更检测：来源重启后，旧代次队列不能与新代次配对。
  if (epoch->station.role == decode::StationRole::Rover) {
    if (current_rover_generation_.has_value() &&
        epoch->completion.generation != *current_rover_generation_) {
      for (const auto& r : rover_queue_) {
        outcomes.push_back(Unpaired{r.epoch, estimation::Reason::Reset});
        ++stats_.rover_unpaired_count;
      }
      rover_queue_.clear();
    }
    current_rover_generation_ = epoch->completion.generation;
  } else {
    if (current_base_generation_.has_value() &&
        epoch->completion.generation != *current_base_generation_) {
      for (const auto& b : base_queue_) {
        if (!b.consumed) {
          outcomes.push_back(UnpairedBase{b.epoch, estimation::Reason::Reset});
          ++stats_.base_unpaired_count;
        }
      }
      base_queue_.clear();
    }
    current_base_generation_ = epoch->completion.generation;
  }

  // 2. 去重与冲突检测（包含 generation 维度隔离）。冲突记录继续留在历史索引，
  // 使同一身份后续重放不会再次进入可配对队列。
  const HistoryKey key{epoch->station.role, epoch->station.source,
                       epoch->completion.generation, epoch->time};
  const auto it = history_records_.find(key);
  if (it != history_records_.end()) {
    if (it->second.is_conflict) {
      // 冲突已知，忽略此重复记录
      if (epoch->station.role == decode::StationRole::Rover) {
        ++stats_.rover_conflict_count;
      } else {
        ++stats_.base_conflict_count;
      }
      auto ready = process_ready_rovers(arrival_ns, false);
      outcomes.insert(outcomes.end(), ready.begin(), ready.end());
      return outcomes;
    }
    if (is_same_content(*it->second.epoch, *epoch)) {
      // 完全一致的重复记录，直接去重忽略
      if (epoch->station.role == decode::StationRole::Rover) {
        ++stats_.rover_duplicate_count;
      } else {
        ++stats_.base_duplicate_count;
      }
      auto ready = process_ready_rovers(arrival_ns, false);
      outcomes.insert(outcomes.end(), ready.begin(), ready.end());
      return outcomes;
    }

    // 相同身份/代次与时刻，但内容不一致 -> 标记冲突并隔离！
    it->second.is_conflict = true;
    if (epoch->station.role == decode::StationRole::Rover) {
      ++stats_.rover_conflict_count;
      for (auto& r : rover_queue_) {
        if (r.epoch->time == epoch->time &&
            r.epoch->station.source == epoch->station.source &&
            r.epoch->completion.generation == epoch->completion.generation) {
          r.is_conflict = true;
        }
      }
    } else {
      ++stats_.base_conflict_count;
      for (auto& b : base_queue_) {
        if (b.epoch->time == epoch->time &&
            b.epoch->station.source == epoch->station.source &&
            b.epoch->completion.generation == epoch->completion.generation) {
          b.is_conflict = true;
        }
      }
    }
    auto ready = process_ready_rovers(arrival_ns, false);
    outcomes.insert(outcomes.end(), ready.begin(), ready.end());
    return outcomes;
  }

  history_records_[key] = HistoryRecord{epoch, arrival_ns, false};

  // 3. 入队。流动站记录带独立截止时刻，基站记录可被多个流动站候选搜索，
  // 但一旦配对成功即标记 consumed，不能重复消费。
  if (epoch->station.role == decode::StationRole::Rover) {
    RoverEntry entry;
    entry.epoch = epoch;
    entry.arrival_ns = arrival_ns;
    const uint64_t safe_deadline =
        (std::numeric_limits<uint64_t>::max() - arrival_ns < wait_timeout_ns_)
            ? std::numeric_limits<uint64_t>::max()
            : (arrival_ns + wait_timeout_ns_);
    entry.deadline_ns = safe_deadline;
    entry.is_conflict = false;
    rover_queue_.push_back(entry);
  } else {
    BaseEntry entry;
    entry.epoch = epoch;
    entry.arrival_ns = arrival_ns;
    entry.consumed = false;
    entry.is_conflict = false;
    base_queue_.push_back(entry);
  }

  // 4. 定案达到截止时间的流动站；此时仍允许使用已到达且未消费的基站候选。
  auto ready = process_ready_rovers(arrival_ns, false);
  outcomes.insert(outcomes.end(), ready.begin(), ready.end());

  // 5. 缓存容量超限驱逐。驱逐事件进入输出并计数，保证输入守恒关系可审计。
  while (rover_queue_.size() > sync_cfg_.max_epochs) {
    outcomes.push_back(
        Unpaired{rover_queue_.front().epoch, estimation::Reason::BufferEvicted});
    ++stats_.rover_evicted_count;
    rover_queue_.pop_front();
  }
  while (base_queue_.size() > sync_cfg_.max_epochs) {
    if (!base_queue_.front().consumed) {
      outcomes.push_back(
          UnpairedBase{base_queue_.front().epoch, estimation::Reason::BufferEvicted});
      ++stats_.base_evicted_count;
    }
    base_queue_.pop_front();
  }

  prune_history(arrival_ns);
  return outcomes;
}

std::vector<PairOutcome> EpochPairer::advance(std::uint64_t now_ns) {
  if (has_arrival_ && now_ns < last_arrival_ns_) {
    throw std::invalid_argument("EpochPairer: advance clock moved backwards");
  }
  has_arrival_ = true;
  last_arrival_ns_ = now_ns;
  auto outcomes = process_ready_rovers(now_ns, false);
  prune_history(now_ns);
  return outcomes;
}

std::vector<PairOutcome> EpochPairer::finish(std::uint64_t now_ns) {
  if (has_arrival_ && now_ns < last_arrival_ns_) {
    throw std::invalid_argument("EpochPairer: finish clock moved backwards");
  }
  has_arrival_ = true;
  last_arrival_ns_ = now_ns;
  auto outcomes = process_ready_rovers(now_ns, true);
  for (const auto& b : base_queue_) {
    if (!b.consumed) {
      outcomes.push_back(
          UnpairedBase{b.epoch, b.is_conflict ? estimation::Reason::Conflict : estimation::Reason::PairTimeout});
      ++stats_.base_unpaired_count;
    }
  }
  rover_queue_.clear();
  base_queue_.clear();
  history_records_.clear();
  return outcomes;
}

std::vector<PairOutcome> EpochPairer::process_ready_rovers(std::uint64_t now_ns,
                                                          bool force_all) {
  std::vector<RoverEntry> ready_rovers;
  std::deque<RoverEntry> remaining_rovers;

  for (auto& r : rover_queue_) {
    if (force_all || r.deadline_ns <= now_ns) {
      ready_rovers.push_back(r);
    } else {
      remaining_rovers.push_back(r);
    }
  }
  rover_queue_ = std::move(remaining_rovers);

  if (ready_rovers.empty()) {
    return {};
  }

  // 稳定排序：按流动站 GPST 与来源稳定序列号处理，保证同一输入顺序得到同一输出。
  std::sort(ready_rovers.begin(), ready_rovers.end(),
            [](const RoverEntry& lhs, const RoverEntry& rhs) {
              if (lhs.epoch->time != rhs.epoch->time) {
                return lhs.epoch->time < rhs.epoch->time;
              }
              return lhs.epoch->completion.sequence < rhs.epoch->completion.sequence;
            });

  std::vector<PairOutcome> outcomes;
  outcomes.reserve(ready_rovers.size());

  for (const auto& rover : ready_rovers) {
    if (rover.is_conflict) {
      outcomes.push_back(Unpaired{rover.epoch, estimation::Reason::Conflict});
      ++stats_.rover_unpaired_count;
      continue;
    }

    // 先在绝对时间差门限内寻找最接近基站历元；同差时按稳定序列号破平局。
    int best_base_idx = -1;
    int64_t best_abs_dt = std::numeric_limits<int64_t>::max();
    uint64_t best_seq = std::numeric_limits<uint64_t>::max();
    int64_t best_dt = 0;
    bool had_base_nearby = false;

    for (std::size_t i = 0; i < base_queue_.size(); ++i) {
      const auto& b = base_queue_[i];
      if (b.consumed || b.is_conflict) {
        continue;
      }

      const int64_t dt_ns = compute_dt_ns(rover.epoch->time, b.epoch->time);
      const int64_t abs_dt = std::abs(dt_ns);

      if (abs_dt <= 2'000'000'000LL) {
        had_base_nearby = true;
      }

      if (abs_dt <= static_cast<int64_t>(sync_cfg_.tolerance_ns) && abs_dt < 1'000'000LL) {
        if (abs_dt < best_abs_dt ||
            (abs_dt == best_abs_dt && b.epoch->completion.sequence < best_seq)) {
          best_base_idx = static_cast<int>(i);
          best_abs_dt = abs_dt;
          best_seq = b.epoch->completion.sequence;
          best_dt = dt_ns;
        }
      }
    }

    if (best_base_idx >= 0) {
      base_queue_[static_cast<std::size_t>(best_base_idx)].consumed = true;
      const uint64_t waited_ns =
          (now_ns >= rover.arrival_ns) ? (now_ns - rover.arrival_ns) : 0;
      outcomes.push_back(EpochPair{base_queue_[static_cast<std::size_t>(best_base_idx)].epoch,
                                   rover.epoch, best_dt, waited_ns});
      ++stats_.rover_paired_count;
      ++stats_.base_paired_count;
    } else {
      estimation::Reason reason = estimation::Reason::PairTimeout;
      if (base_queue_.empty()) {
        reason = estimation::Reason::BaseMissing;
      } else if (had_base_nearby) {
        reason = estimation::Reason::TimeMismatch;
      } else {
        reason = estimation::Reason::PairTimeout;
      }
      outcomes.push_back(Unpaired{rover.epoch, reason});
      ++stats_.rover_unpaired_count;
    }
  }

  return outcomes;
}

void EpochPairer::prune_history(std::uint64_t now_ns) {
  // 驱逐超过 max_age_ns_ 的基站记录
  while (!base_queue_.empty() &&
         (now_ns >= base_queue_.front().arrival_ns) &&
         (now_ns - base_queue_.front().arrival_ns > max_age_ns_)) {
    if (!base_queue_.front().consumed) {
      ++stats_.base_unpaired_count;
    }
    base_queue_.pop_front();
  }

  // 清理过期的去重索引
  for (auto it = history_records_.begin(); it != history_records_.end();) {
    if (now_ns >= it->second.arrival_ns &&
        (now_ns - it->second.arrival_ns > max_age_ns_)) {
      it = history_records_.erase(it);
    } else {
      ++it;
    }
  }

  // 严格限制历史去重索引容量，超出时逐出最老到达记录
  while (history_records_.size() > max_history_records_ && !history_records_.empty()) {
    auto oldest_it = history_records_.begin();
    for (auto it = history_records_.begin(); it != history_records_.end(); ++it) {
      if (it->second.arrival_ns < oldest_it->second.arrival_ns) {
        oldest_it = it;
      }
    }
    history_records_.erase(oldest_it);
  }
}

}  // namespace rtk::sync
