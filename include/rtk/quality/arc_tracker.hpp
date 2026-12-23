#pragma once

#include "rtk/core/gnss_time.hpp"
#include "rtk/core/satellite_id.hpp"
#include "rtk/core/signal_id.hpp"
#include "rtk/decode/events.hpp"
#include "rtk/decode/observation.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::quality {

struct DetectionEvidence {
  std::string detector_name;  // 检测器名称，如 GeometryFree/MelbourneWubbena/PhaseDoppler
  double value = 0.0;         // 检测统计量，单位由 unit 指定
  double threshold = 0.0;     // 与 value 同单位的判定门限
  std::string unit;            // "m"、"cycle"、"s" 或 "Hz"
  bool passed = true;          // 是否通过该检测器
  bool is_suspect = false;     // 可疑但未必足以断弧，例如 MW 受码多路径影响
  std::string detail;          // 面向日志/审计的补充说明
};

enum class ArcStatus {
  Continuous,
  NewArc,
  Terminated,
  Missing,
  Unusable
};

inline std::string_view to_string(ArcStatus status) noexcept {
  switch (status) {
    case ArcStatus::Continuous: return "continuous";
    case ArcStatus::NewArc: return "new_arc";
    case ArcStatus::Terminated: return "terminated";
    case ArcStatus::Missing: return "missing";
    case ArcStatus::Unusable: return "unusable";
  }
  return "unknown";
}

struct SignalQualityRecord {
  core::SatelliteId satellite;              // 卫星身份
  core::SignalId signal;                    // 信号身份
  std::optional<decode::ArcId> arc_id;      // 当前连续弧编号
  bool is_valid = false;                    // 本历元是否可用于相位模型
  std::uint32_t lock_count = 0;             // 当前弧已连续接收的历元数（内部计数，非协议原始计数）
  std::optional<core::GnssTime> continuous_since; // 当前弧起始 GPST
  double continuous_seconds = 0.0;          // 当前弧持续时长，s
  ArcStatus status = ArcStatus::Unusable;   // 本历元弧状态
  std::optional<std::string> termination_reason; // 断弧/拒绝原因
  std::vector<DetectionEvidence> evidences; // 该信号本历元的检测证据

  SignalQualityRecord(core::SatelliteId sat, core::SignalId sig)
      : satellite(sat), signal(sig) {}
};

struct QualityEpoch {
  decode::StationId station;                 // 站点身份
  core::GnssTime time;                        // 历元连续 GPST
  std::uint64_t generation = 0;               // 接收机流代次；变化会切断历史弧
  std::vector<SignalQualityRecord> records;   // 本历元所有输入信号的质量记录
  bool receiver_clock_jump_detected = false;  // 是否检测到站级接收机钟跳

  const SignalQualityRecord* find(core::SatelliteId sat, core::SignalId sig) const noexcept;
  bool has_valid_phase(core::SatelliteId sat, core::SignalId sig) const noexcept;
  std::optional<decode::ArcId> get_arc_id(core::SatelliteId sat, core::SignalId sig) const noexcept;
};

struct ArcTrackerConfig {
  double sample_interval_s = 1.0;        // 期望采样间隔，s
  double max_gap_factor = 1.5;           // 超过该倍数视为历元间断
  double iono_rate_allowance_mps = 0.02; // GF 变化允许的电离层速率，m/s
  double gf_sigma_factor = 5.0;          // GF 检测阈值的标准差倍数
  std::size_t mw_history_size = 30;      // MW 滑窗最大样本数
  std::size_t mw_min_history = 5;        // 启用 MW 统计所需最少样本数
  double mw_sigma_factor = 5.0;          // MW 阈值的标准差倍数
  double mw_suspect_cycles = 3.5;        // MW 可疑阈值，cycle
  double doppler_sigma_default_hz = 0.10; // 缺失多普勒精度时的先验标准差，Hz
  double phase_doppler_sigma_factor = 5.0; // 相位-多普勒检验标准差倍数
  double clock_jump_ratio = 0.5;         // 同符号超门限相位-多普勒残差的卫星比例
  double phase_noise_a_m = 0.003;        // 相位噪声常数项，m
  double phase_noise_b_m = 0.003;        // 相位噪声仰角项，m
  double code_noise_a_m = 0.30;          // 码噪声常数项，m
  double code_noise_b_m = 0.30;          // 码噪声仰角项，m
};

class ArcTracker {
 public:
  explicit ArcTracker(ArcTrackerConfig config = {});

  /**
   * 处理单站历元观测，更新周跳检测与观测弧跟踪状态。
   * 历元必须按连续 GPST 单调输入；按值复制并持有内部历史状态，不引用外部临时缓冲区。
   * generation 变化、时间倒退或超出最大间隔会清理相关连续弧。
   */
  QualityEpoch observe(const decode::MeasurementEpoch& epoch);

  /**
   * 重置跟踪器所有内部状态。
   */
  void reset();

  const ArcTrackerConfig& config() const noexcept { return config_; }

 private:
  struct ActiveArcState {
    std::uint64_t arc_number = 0;
    std::uint32_t lock_count = 0;
    core::GnssTime start_time{0, 0};
    double continuous_seconds = 0.0;
    bool is_active = false;
  };

  struct PreviousObservation {
    core::GnssTime time;
    double phase_cycles = 0.0;
    double wavelength_m = 0.0;
    std::optional<double> doppler_hz;
    std::optional<double> pseudorange_m;
    std::optional<double> lock_seconds;
    double elevation_rad = 0.5;  // 默认用于先验方差计算
  };

  struct MwHistory {
    std::deque<double> values;
  };

  struct SatellitePreviousEpoch {
    core::GnssTime time;
    std::optional<double> gf_m;
    std::map<core::SignalId, PreviousObservation> signals;
  };

  ArcTrackerConfig config_;
  bool has_history_ = false;
  core::GnssTime last_epoch_time_{0, 0};
  std::uint64_t last_generation_ = 0;
  decode::StationId station_{decode::StationRole::Rover, ""};

  // 每 (SatelliteId, SignalId) 的单调弧号生成器；reset 清理活跃状态，但不回退已分配编号
  std::map<std::pair<core::SatelliteId, core::SignalId>, std::uint64_t> arc_counter_;

  // 每 (SatelliteId, SignalId) 的活跃弧状态，保存起始时刻、锁定计数和持续时长
  std::map<std::pair<core::SatelliteId, core::SignalId>, ActiveArcState> active_arcs_;

  // 每星前一历元观测历史，用于 GF、相位-多普勒和时间间隔检查
  std::map<core::SatelliteId, SatellitePreviousEpoch> sat_history_;

  // 每星 MW 历史滑窗，用于中位数/离散度门限估计
  std::map<core::SatelliteId, MwHistory> mw_history_;
};

}  // namespace rtk::quality
