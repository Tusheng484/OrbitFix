#include "rtk/quality/arc_tracker.hpp"
#include "rtk/models/signal_profile.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace rtk::quality {

namespace {

inline double get_wavelength(const core::SignalId& sig, double freq_hz) noexcept {
  if (const auto profile = models::dual_profile(sig.constellation()); profile.has_value()) {
    if (sig == profile->first) return profile->first_wavelength_m();
    if (sig == profile->second) return profile->second_wavelength_m();
  }
  if (freq_hz > 0.0) {
    return models::kSpeedOfLightMps / freq_hz;
  }
  return 0.0;
}

double compute_median(std::vector<double>& v) {
  if (v.empty()) return 0.0;
  const std::size_t n = v.size();
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(n / 2), v.end());
  if (n % 2 != 0) {
    return v[n / 2];
  }
  const double mid2 = v[n / 2];
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>((n - 1) / 2), v.end());
  const double mid1 = v[(n - 1) / 2];
  return 0.5 * (mid1 + mid2);
}

double compute_mad(const std::deque<double>& dq, double median_val) {
  // 用 MAD（median absolute deviation）估计稳健离散度，避免单个周跳样本
  // 直接把滑窗标准差抬高而掩盖后续异常。
  if (dq.size() < 2) return 0.5;
  std::vector<double> diffs;
  diffs.reserve(dq.size());
  for (double x : dq) {
    diffs.push_back(std::abs(x - median_val));
  }
  return compute_median(diffs);
}

}  // namespace

const SignalQualityRecord* QualityEpoch::find(core::SatelliteId sat,
                                             core::SignalId sig) const noexcept {
  for (const auto& rec : records) {
    if (rec.satellite == sat && rec.signal == sig) {
      return &rec;
    }
  }
  return nullptr;
}

bool QualityEpoch::has_valid_phase(core::SatelliteId sat,
                                  core::SignalId sig) const noexcept {
  const auto* rec = find(sat, sig);
  return rec != nullptr && rec->is_valid && rec->arc_id.has_value();
}

std::optional<decode::ArcId> QualityEpoch::get_arc_id(
    core::SatelliteId sat, core::SignalId sig) const noexcept {
  const auto* rec = find(sat, sig);
  if (rec != nullptr) {
    return rec->arc_id;
  }
  return std::nullopt;
}

ArcTracker::ArcTracker(ArcTrackerConfig config) : config_(config) {}

void ArcTracker::reset() {
  has_history_ = false;
  last_epoch_time_ = core::GnssTime{0, 0};
  last_generation_ = 0;
  active_arcs_.clear();
  sat_history_.clear();
  mw_history_.clear();
}

QualityEpoch ArcTracker::observe(const decode::MeasurementEpoch& epoch) {
  // 本函数按“站级事件 -> 单星组合 -> 单信号状态机”的顺序处理一个历元；
  // 任何站级重置都会使连续弧失效，但仍返回本历元的可审计记录。
  station_ = epoch.station;

  QualityEpoch result;
  result.station = epoch.station;
  result.time = epoch.time;
  result.generation = epoch.completion.generation;

  // 1. Generation 变更或接收机重启检测
  bool global_reset = false;
  std::string global_reset_reason;

  if (epoch.receiver_reset) {
    global_reset = true;
    global_reset_reason = "ReceiverReset";
  } else if (has_history_ && epoch.completion.generation != last_generation_) {
    global_reset = true;
    global_reset_reason = "GenerationChanged";
  } else if (epoch.receiver_time_status.has_value() && *epoch.receiver_time_status < 80) {
    // 依据 NovAtel 规范，低于 COARSE (80) 的时钟未建立有效纳秒/微秒时标，严禁维持连续载波弧段 (R06)
    global_reset = true;
    global_reset_reason = "UnreliableReceiverClock";
  }

  // 2. 时间倒退或超时检测
  double dt_s = 0.0;
  if (has_history_ && !global_reset) {
    const std::int64_t d_sec = epoch.time.seconds() - last_epoch_time_.seconds();
    const std::int32_t d_nsec = epoch.time.nanoseconds() - last_epoch_time_.nanoseconds();
    dt_s = static_cast<double>(d_sec) + static_cast<double>(d_nsec) * 1e-9;

    const double gap_limit = (config_.sample_interval_s > 0.0)
                                 ? (config_.max_gap_factor * config_.sample_interval_s)
                                 : 5.0;
    if (dt_s <= 0.0) {
      global_reset = true;
      global_reset_reason = "ClockRegression";
    } else if (dt_s > gap_limit) {
      global_reset = true;
      global_reset_reason = "TimeGapExceeded";
    }
  }

  last_generation_ = epoch.completion.generation;
  last_epoch_time_ = epoch.time;
  has_history_ = true;

  // 3. 组织本历元按卫星划分的观测。中间结构先保存检测量，待 GF/MW
  // 等跨信号组合完成后，再统一生成对外 SignalQualityRecord。
  struct IntermediateSignal {
    const decode::SignalMeasurement* measurement = nullptr;
    double wavelength_m = 0.0;
    bool hardware_pass = true;
    std::optional<std::string> hardware_fault_reason;
    std::vector<DetectionEvidence> evidences;
    std::optional<double> phase_doppler_res_m;
    double phase_doppler_thresh_m = 0.0;
  };

  struct IntermediateSat {
    std::map<core::SignalId, IntermediateSignal> sigs;
    std::optional<double> gf_m;
    std::optional<double> mw_cycles;
    bool gf_slip = false;
    bool gf_checked = false;
    std::optional<std::string> gf_fault_reason;
    std::vector<DetectionEvidence> sat_evidences;
  };

  std::map<core::SatelliteId, IntermediateSat> current_sats;

  // 第一遍循环：基本有效性与硬件标志。这里不直接分配新弧，避免后续
  // GF/MW 或相位-多普勒检测失败时留下看似连续的弧号。
  for (const auto& m : epoch.signals) {
    IntermediateSignal isig;
    isig.measurement = &m;
    isig.wavelength_m = get_wavelength(m.signal, m.frequency_hz);

    if (!m.phase_cycles.has_value()) {
      isig.hardware_pass = false;
      isig.hardware_fault_reason = "MissingPhaseCycles";
      current_sats[m.satellite].sigs[m.signal] = isig;
      continue;
    }

    // 协议失锁标志
    if (m.loss_of_lock.value_or(false)) {
      isig.hardware_pass = false;
      isig.hardware_fault_reason = "LossOfLockFlag";
      isig.evidences.push_back(
          {"HardwareFlag", 1.0, 0.0, "", false, false, "LossOfLock flag asserted"});
    }

    // RINEX LLI bit 0 (Loss of lock / cycle slip)
    if (m.rinex_lli.has_value() && ((*m.rinex_lli & 1) != 0)) {
      isig.hardware_pass = false;
      isig.hardware_fault_reason = "LliBit0";
      isig.evidences.push_back(
          {"HardwareFlag", static_cast<double>(*m.rinex_lli), 0.0, "", false, false, "RINEX LLI bit 0 set"});
    }

    // 半周不明确检查 (依据 parity_known / RINEX LLI bit 1)
    if (m.half_cycle_ambiguous.value_or(false)) {
      isig.hardware_pass = false;
      isig.hardware_fault_reason = "HalfCycleAmbiguous";
      isig.evidences.push_back(
          {"HardwareFlag", 1.0, 0.0, "", false, false, "Half-cycle ambiguity reported"});
    }

    // 锁定时长回退检查
    if (sat_history_.count(m.satellite) != 0 &&
        sat_history_[m.satellite].signals.count(m.signal) != 0) {
      const auto& prev_obs = sat_history_[m.satellite].signals[m.signal];
      if (m.tracking.lock_seconds.has_value() && prev_obs.lock_seconds.has_value()) {
        if (*m.tracking.lock_seconds < *prev_obs.lock_seconds) {
          isig.hardware_pass = false;
          isig.hardware_fault_reason = "LockSecondsRegression";
          isig.evidences.push_back(
              {"HardwareFlag", *m.tracking.lock_seconds, *prev_obs.lock_seconds, "s", false, false,
               "Lock seconds regressed"});
        }
      }
    }

    current_sats[m.satellite].sigs[m.signal] = isig;
  }

  // 第二遍循环：相位/多普勒检验与几何无关组合（GF）/ Melbourne-Wubbena（MW）。
  // GF 以米计，MW 以周计；两者分别覆盖电离层变化和宽巷模糊度跳变。
  struct ClockEvidence {
    core::Constellation constellation;
    core::SatelliteId satellite;
    double residual_m = 0.0;
  };
  std::vector<ClockEvidence> pd_residuals;

  for (auto& [sat, isat] : current_sats) {
    const bool has_sat_history = (sat_history_.count(sat) != 0);

    // 2.1 相位/多普勒检验
    for (auto& [sig, isig] : isat.sigs) {
      if (!isig.hardware_pass || !isig.measurement->phase_cycles.has_value()) {
        continue;
      }

      if (has_sat_history && sat_history_[sat].signals.count(sig) != 0 && dt_s > 0.0) {
        const auto& prev_obs = sat_history_[sat].signals[sig];
        const double phi_curr = *isig.measurement->phase_cycles;
        const double phi_prev = prev_obs.phase_cycles;
        const double delta_l_m = isig.wavelength_m * (phi_curr - phi_prev);

        if (isig.measurement->doppler_hz.has_value() && prev_obs.doppler_hz.has_value()) {
          const double d_curr = *isig.measurement->doppler_hz;
          const double d_prev = *prev_obs.doppler_hz;
          const double mean_doppler = 0.5 * (d_curr + d_prev);
          const double pred_delta_l_m = -isig.wavelength_m * mean_doppler * dt_s;
          const double res_m = delta_l_m - pred_delta_l_m;

          const double dop_sigma = isig.measurement->tracking.doppler_sigma_hz.value_or(
              config_.doppler_sigma_default_hz);
          const double phase_sigma_m = std::sqrt(
              config_.phase_noise_a_m * config_.phase_noise_a_m +
              config_.phase_noise_b_m * config_.phase_noise_b_m);
          const double sigma_pd = std::sqrt(
              2.0 * phase_sigma_m * phase_sigma_m +
              std::pow(isig.wavelength_m * dt_s * 0.5, 2.0) * (2.0 * dop_sigma * dop_sigma));
          const double thresh_m = config_.phase_doppler_sigma_factor * sigma_pd;

          isig.phase_doppler_res_m = res_m;
          isig.phase_doppler_thresh_m = thresh_m;

          const bool pd_pass = std::abs(res_m) <= thresh_m;
          isig.evidences.push_back(
              {"PhaseDoppler", std::abs(res_m), thresh_m, "m", pd_pass, false,
               pd_pass ? "Phase/Doppler residual within limit" : "Phase/Doppler jump detected"});

          const auto profile = models::dual_profile(sat.constellation());
          if (profile.has_value() && sig == profile->first) {
            pd_residuals.push_back({sat.constellation(), sat, res_m});
          }
        } else {
          isig.evidences.push_back(
              {"PhaseDoppler", 0.0, 0.0, "m", true, false,
               "Doppler missing, test unavailable; arc maintained"});
        }
      }
    }

    // 2.2 按星座配置查找双频信号，禁止把 GPS 频率规则套到 BDS。
    const auto profile = models::dual_profile(sat.constellation());
    IntermediateSignal* l1_sig = nullptr;
    IntermediateSignal* l2_sig = nullptr;
    if (profile.has_value()) {
      auto first = isat.sigs.find(profile->first);
      auto second = isat.sigs.find(profile->second);
      if (first != isat.sigs.end()) l1_sig = &first->second;
      if (second != isat.sigs.end()) l2_sig = &second->second;
    }

    // 2.3 GF 组合检验
    if (l1_sig != nullptr && l2_sig != nullptr &&
        l1_sig->hardware_pass && l2_sig->hardware_pass &&
        l1_sig->measurement->phase_cycles.has_value() &&
        l2_sig->measurement->phase_cycles.has_value()) {
      const double l1_m = l1_sig->wavelength_m * (*l1_sig->measurement->phase_cycles);
      const double l2_m = l2_sig->wavelength_m * (*l2_sig->measurement->phase_cycles);
      const double gf_curr = l1_m - l2_m;
      isat.gf_m = gf_curr;

      if (has_sat_history && sat_history_[sat].gf_m.has_value() && dt_s > 0.0) {
        isat.gf_checked = true;
        const double d_gf = std::abs(gf_curr - *sat_history_[sat].gf_m);
        const double sigma_l1 = std::sqrt(
            config_.phase_noise_a_m * config_.phase_noise_a_m +
            config_.phase_noise_b_m * config_.phase_noise_b_m);
        const double sigma_l2 = sigma_l1;
        const double sigma_gf = std::sqrt(sigma_l1 * sigma_l1 + sigma_l2 * sigma_l2);
        const double thresh_gf = config_.gf_sigma_factor * sigma_gf +
                                 config_.iono_rate_allowance_mps * dt_s;

        const bool gf_pass = d_gf <= thresh_gf;
        DetectionEvidence ev{"GeometryFree", d_gf, thresh_gf, "m", gf_pass, false,
                             gf_pass ? "GF step within threshold" : "GF cycle slip detected"};
        isat.sat_evidences.push_back(ev);
        l1_sig->evidences.push_back(ev);
        l2_sig->evidences.push_back(ev);

        if (!gf_pass) {
          isat.gf_slip = true;
          isat.gf_fault_reason = "GeometryFreeSlip";
        }
      }
    }

    // 2.4 MW 组合检验
    if (l1_sig != nullptr && l2_sig != nullptr &&
        l1_sig->hardware_pass && l2_sig->hardware_pass &&
        l1_sig->measurement->phase_cycles.has_value() &&
        l2_sig->measurement->phase_cycles.has_value() &&
        l1_sig->measurement->pseudorange_m.has_value() &&
        l2_sig->measurement->pseudorange_m.has_value()) {
      const double phi1 = *l1_sig->measurement->phase_cycles;
      const double phi2 = *l2_sig->measurement->phase_cycles;
      const double p1 = *l1_sig->measurement->pseudorange_m;
      const double p2 = *l2_sig->measurement->pseudorange_m;

      const double f1 = profile->first_hz;
      const double f2 = profile->second_hz;
      const double lambda_w = models::kSpeedOfLightMps / (f1 - f2);

      const double l_w = (f1 * (l1_sig->wavelength_m * phi1) - f2 * (l2_sig->wavelength_m * phi2)) / (f1 - f2);
      const double p_n = (f1 * p1 + f2 * p2) / (f1 + f2);
      const double mw_curr = (l_w - p_n) / lambda_w;
      isat.mw_cycles = mw_curr;

      auto& mw_dq = mw_history_[sat].values;
      mw_dq.push_back(mw_curr);
      if (mw_dq.size() > config_.mw_history_size) {
        mw_dq.pop_front();
      }

      if (mw_dq.size() >= config_.mw_min_history) {
        std::vector<double> copy_vals(mw_dq.begin(), mw_dq.end());
        const double med = compute_median(copy_vals);
        const double mad = compute_mad(mw_dq, med);
        const double sigma_mw = 1.4826 * mad;
        const double thresh_mw = std::max(config_.mw_sigma_factor * sigma_mw, config_.mw_suspect_cycles);
        const double diff = std::abs(mw_curr - med);

        const bool mw_pass = diff <= thresh_mw;
        DetectionEvidence ev{"MelbourneWubbena", diff, thresh_mw, "cycle", mw_pass, !mw_pass,
                             mw_pass ? "MW within robust bounds" : "MW anomaly (suspect multipath)"};
        isat.sat_evidences.push_back(ev);
        l1_sig->evidences.push_back(ev);
        l2_sig->evidences.push_back(ev);
      }
    }
  }

  // 4. 整站接收机钟跳识别与分系统第一频点共模钟漂提取。
  // 先按信号汇总相位-多普勒残差，再以跨星共模分量识别站级事件，避免把
  // 同一接收机钟跳误判为每颗卫星独立周跳。
  bool receiver_clock_jump = false;
  std::map<core::Constellation, double> constellation_clock_drift;

  if (!pd_residuals.empty()) {
    std::map<core::Constellation, std::vector<double>> res_by_constell;
    for (const auto& ev : pd_residuals) {
      res_by_constell[ev.constellation].push_back(ev.residual_m);
    }
    for (auto& [c, res_vec] : res_by_constell) {
      if (res_vec.size() >= 2) {
        std::sort(res_vec.begin(), res_vec.end());
        constellation_clock_drift[c] = res_vec[res_vec.size() / 2];
      }
    }

    std::size_t pos_anom = 0;
    std::size_t neg_anom = 0;
    std::size_t tested = 0;
    // 钟跳门限：必须显著高于正常采样间隔下多普勒积分的误差（1Hz下约为1.0m，随采样间隔线性放宽）
    // 真实的接收机毫秒钟跳至少为 1ms (~300km) 或微秒级钟跳 (>300m) 或大跳变 (>=2m)
    const double clock_jump_thresh_m = std::max(0.75, 1.0 * dt_s);

    for (const auto& evidence : pd_residuals) {
      const double res = evidence.residual_m;
      tested++;
      if (res > clock_jump_thresh_m) {
        pos_anom++;
      } else if (res < -clock_jump_thresh_m) {
        neg_anom++;
      }
    }

    if (tested >= 2) {
      // 同一符号的异常残差占比超过配置门槛，才把该方向解释为站级共模钟跳；
      // 正负方向分别统计，避免少量独立卫星异常触发全站重置。
      const double ratio_pos = static_cast<double>(pos_anom) / static_cast<double>(tested);
      const double ratio_neg = static_cast<double>(neg_anom) / static_cast<double>(tested);
      if (ratio_pos > config_.clock_jump_ratio || ratio_neg > config_.clock_jump_ratio) {
        receiver_clock_jump = true;
      }
    }
  }

  if (receiver_clock_jump) {
    result.receiver_clock_jump_detected = true;
  }

  std::size_t clock_gps_count = 0;
  std::size_t clock_bds_count = 0;
  for (const auto& evidence : pd_residuals) {
    if (evidence.satellite.constellation() == core::Constellation::GPS) ++clock_gps_count;
    if (evidence.satellite.constellation() == core::Constellation::BeiDou) ++clock_bds_count;
  }
  const std::string clock_detail =
      "Receiver clock jump detected from metre-domain first-frequency evidence: GPS=" +
      std::to_string(clock_gps_count) + ", BDS=" + std::to_string(clock_bds_count);

  // 5. 确定每个信号的最终状态、弧号分配与 QualityRecord；硬件、GF、相位-多普勒
  // 或站级钟跳会阻止弧延续，MW 异常作为可疑证据记录但不单独断弧。
  for (auto& [sat, isat] : current_sats) {
    for (auto& [sig, isig] : isat.sigs) {
      SignalQualityRecord rec(sat, sig);
      rec.evidences = isig.evidences;

      const auto key = std::make_pair(sat, sig);
      bool is_valid = false;
      std::optional<std::string> fail_reason;

      if (receiver_clock_jump) {
        is_valid = false;
        fail_reason = "ReceiverClockJump";
        rec.evidences.push_back(
            {"ReceiverClock", 1.0, config_.clock_jump_ratio, "", false, false,
             clock_detail});
      } else if (global_reset) {
        is_valid = false;
        fail_reason = global_reset_reason;
      } else if (!isig.hardware_pass) {
        is_valid = false;
        fail_reason = isig.hardware_fault_reason;
      } else if (isat.gf_slip) {
        is_valid = false;
        fail_reason = isat.gf_fault_reason;
      } else if (isig.phase_doppler_res_m.has_value()) {
        double common_clock_drift_m = 0.0;
        if (constellation_clock_drift.count(sat.constellation())) {
          common_clock_drift_m = constellation_clock_drift[sat.constellation()];
        }
        const double rel_res_m = *isig.phase_doppler_res_m - common_clock_drift_m;
        const double min_slip_thresh_m = 0.75 * isig.wavelength_m;
        const double effective_thresh_m = std::max(isig.phase_doppler_thresh_m, min_slip_thresh_m);

        if (std::abs(rel_res_m) > effective_thresh_m) {
          is_valid = false;
          fail_reason = "PhaseDopplerSlip";
        } else {
          is_valid = true;
        }
      } else {
        is_valid = true;
      }

      rec.is_valid = is_valid;
      rec.termination_reason = fail_reason;

      if (is_valid) {
        if (active_arcs_[key].is_active) {
          rec.status = ArcStatus::Continuous;
          active_arcs_[key].lock_count++;
          rec.lock_count = active_arcs_[key].lock_count;
          rec.arc_id = decode::ArcId{station_, sat, sig, active_arcs_[key].arc_number};
          const std::int64_t d_sec = epoch.time.seconds() - active_arcs_[key].start_time.seconds();
          const std::int32_t d_nsec = epoch.time.nanoseconds() - active_arcs_[key].start_time.nanoseconds();
          const double elapsed_s = static_cast<double>(d_sec) + static_cast<double>(d_nsec) * 1e-9;
          active_arcs_[key].continuous_seconds = elapsed_s;
          rec.continuous_since = active_arcs_[key].start_time;
          rec.continuous_seconds = elapsed_s;
        } else {
          arc_counter_[key]++;
          active_arcs_[key].arc_number = arc_counter_[key];
          active_arcs_[key].lock_count = 1;
          active_arcs_[key].start_time = epoch.time;
          active_arcs_[key].continuous_seconds = 0.0;
          active_arcs_[key].is_active = true;
          rec.status = ArcStatus::NewArc;
          rec.lock_count = 1;
          rec.arc_id = decode::ArcId{station_, sat, sig, active_arcs_[key].arc_number};
          rec.continuous_since = epoch.time;
          rec.continuous_seconds = 0.0;
        }
      } else {
        rec.arc_id = std::nullopt;
        rec.continuous_since = std::nullopt;
        rec.continuous_seconds = 0.0;
        if (active_arcs_[key].is_active) {
          rec.status = ArcStatus::Terminated;
          active_arcs_[key].is_active = false;
          active_arcs_[key].lock_count = 0;
          active_arcs_[key].continuous_seconds = 0.0;
          active_arcs_[key].start_time = core::GnssTime{0, 0};
        } else {
          rec.status = isig.measurement->phase_cycles.has_value() ? ArcStatus::Unusable
                                                                 : ArcStatus::Missing;
        }
      }

      result.records.push_back(rec);
    }
  }

  // 6. 检查前一历元存在但本历元缺失的信号（失星中断弧），补发 Missing
  // 记录使下游能明确区分失星和本历元从未出现的信号。
  for (auto& [key, arc_state] : active_arcs_) {
    if (arc_state.is_active) {
      const auto sat = key.first;
      const auto sig = key.second;
      if (current_sats.count(sat) == 0 || current_sats[sat].sigs.count(sig) == 0) {
        SignalQualityRecord rec(sat, sig);
        rec.is_valid = false;
        rec.arc_id = std::nullopt;
        rec.continuous_since = std::nullopt;
        rec.continuous_seconds = 0.0;
        rec.status = ArcStatus::Missing;
        rec.lock_count = 0;
        rec.termination_reason = "MissingObservation";
        arc_state.is_active = false;
        arc_state.lock_count = 0;
        arc_state.continuous_seconds = 0.0;
        arc_state.start_time = core::GnssTime{0, 0};
        result.records.push_back(rec);
      }
    }
  }

  // 7. 更新内部 sat_history_ 供下一历元比对。发生站级钟跳/重置时清空
  // 所有组合历史，避免把事件前后的样本跨边界比较。
  if (receiver_clock_jump || global_reset) {
    active_arcs_.clear();
    sat_history_.clear();
    mw_history_.clear();
  } else {
    sat_history_.clear();
    for (const auto& [sat, isat] : current_sats) {
      SatellitePreviousEpoch sat_prev;
      sat_prev.time = epoch.time;
      sat_prev.gf_m = isat.gf_m;

      for (const auto& [sig, isig] : isat.sigs) {
        if (isig.measurement->phase_cycles.has_value() && isig.hardware_pass &&
            !isat.gf_slip) {
          PreviousObservation pobs;
          pobs.time = epoch.time;
          pobs.phase_cycles = *isig.measurement->phase_cycles;
          pobs.wavelength_m = isig.wavelength_m;
          pobs.doppler_hz = isig.measurement->doppler_hz;
          pobs.pseudorange_m = isig.measurement->pseudorange_m;
          pobs.lock_seconds = isig.measurement->tracking.lock_seconds;
          sat_prev.signals[sig] = pobs;
        }
      }
      if (!sat_prev.signals.empty()) {
        sat_history_[sat] = sat_prev;
      }
    }
  }

  return result;
}

}  // namespace rtk::quality
