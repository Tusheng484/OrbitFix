#include "rtk/engine/tcp_stream.hpp"
#include "rtk/decode/novatel.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace rtk::engine {
namespace {
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t signal_stop = 0;
void handle_stop(int) { signal_stop = 1; }
struct StopSignals {
  using Handler = void (*)(int);
  Handler previous_int, previous_term;
  StopSignals() {
    signal_stop = 0;
    previous_int = std::signal(SIGINT, handle_stop);
    previous_term = std::signal(SIGTERM, handle_stop);
  }
  ~StopSignals() {
    std::signal(SIGINT, previous_int);
    std::signal(SIGTERM, previous_term);
  }
};
struct Packet {
  std::size_t station = 0;
  std::string state;
  std::vector<std::uint8_t> bytes;
  std::uint64_t generation = 0, arrival_ns = 0;
};

class Receivers {
 public:
  explicit Receivers(const SolveConfig& config) : start_(Clock::now()) {
    sources_.push_back(std::make_unique<io::TcpSource>(*config.input.rover.tcp));
    if (config.input.base) sources_.push_back(std::make_unique<io::TcpSource>(*config.input.base->tcp));
    try {
      for (std::size_t i = 0; i < sources_.size(); ++i) {
        threads_.emplace_back([this, i] { receive(i); });
      }
    } catch (...) { stop(); throw; }
  }
  ~Receivers() { stop(); }
  void stop() noexcept {
    stopped_.store(true);
    for (auto& source : sources_) source->interrupt();
    changed_.notify_all();
    for (auto& thread : threads_) if (thread.joinable()) thread.join();
  }
  std::uint64_t now_ns() const {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start_).count());
  }
  // Clock sampling and dequeue share the enqueue lock: a heartbeat never overtakes queued input.
  std::optional<Packet> next(std::uint64_t& now) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (queue_.empty() && failure_.empty() && !stopped_) changed_.wait_for(lock, std::chrono::milliseconds(20));
    if (!failure_.empty()) throw std::runtime_error(failure_);
    if (queue_.empty()) { now = now_ns(); return std::nullopt; }
    auto packet = std::move(queue_.front()); queue_.pop_front();
    queued_bytes_[packet.station] -= packet.bytes.size();
    now = packet.arrival_ns;
    return packet;
  }
 private:
  bool publish(std::size_t i, std::string state, std::vector<std::uint8_t> bytes = {}) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopped_) return false;
    if (queued_bytes_[i] + bytes.size() > sources_[i]->config().max_queue_bytes || queue_.size() >= 4096) {
      failure_ = "TCP " + std::string(i == 0 ? "rover" : "base") + " queue overflow; stream continuity lost";
      changed_.notify_all(); return false;
    }
    queued_bytes_[i] += bytes.size();
    queue_.push_back({i, std::move(state), std::move(bytes), sources_[i]->generation(), now_ns()});
    changed_.notify_all(); return true;
  }
  void receive(std::size_t i) noexcept {
    try {
      auto& source = *sources_[i];
      const auto& cfg = source.config();
      std::uint32_t retries = 0;
      while (!stopped_) {
        if (!publish(i, "connecting")) return;
        if (source.connect()) {
          if (!publish(i, "connected")) return;
          auto last_data = Clock::now();
          while (!stopped_) {
            const auto idle_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - last_data).count();
            if (idle_ms >= cfg.idle_timeout_ms) break;
            const auto remaining_ms = cfg.idle_timeout_ms - static_cast<std::uint32_t>(idle_ms);
            const auto n = source.receive_into_queue(16384, remaining_ms);
            if (stopped_) return;
            if (n < 0) break;
            if (n > 0) {
              if (source.is_overflowed()) throw std::runtime_error("TCP byte queue overflow; stream continuity lost");
              last_data = Clock::now();
              if (!publish(i, "data", source.pop_bytes(static_cast<std::size_t>(n)))) return;
            } else if (Clock::now() - last_data >= std::chrono::milliseconds(cfg.idle_timeout_ms)) {
              break;
            }
          }
          source.disconnect();
        }
        if (stopped_) return;
        if (!publish(i, "retrying")) return;
        if (retries >= cfg.max_retries) throw std::runtime_error("TCP retry budget exhausted");
        const double seconds = std::min(30.0, cfg.retry_backoff_base_s * static_cast<double>(1ULL << std::min(retries, 20U)));
        ++retries;
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait_for(lock, std::chrono::duration<double>(seconds), [&] { return stopped_.load(); });
      }
    } catch (const std::exception& e) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!stopped_) failure_ = std::string("TCP ") + (i == 0 ? "rover: " : "base: ") + e.what();
      changed_.notify_all();
    }
  }
  Clock::time_point start_;
  std::atomic<bool> stopped_{false};
  std::vector<std::unique_ptr<io::TcpSource>> sources_;
  std::vector<std::thread> threads_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::deque<Packet> queue_;
  std::array<std::size_t, 2> queued_bytes_{};
  std::string failure_;
};
}

nlohmann::json run_tcp_stream(const SolveConfig& config, navigation::NavigationStore& store,
                             const navigation::OrbitCatalog& catalog, const TcpStreamCallbacks& callbacks) {
  std::vector<decode::NovatelDecoder> decoders;
  decoders.emplace_back(decode::StationId{decode::StationRole::Rover, config.input.rover.station_id}, catalog);
  if (config.input.base) decoders.emplace_back(decode::StationId{decode::StationRole::Base, config.input.base->station_id}, catalog);
  std::array<std::uint64_t, 2> sequences{}, last_report{};
  std::uint64_t navigation_sequence = 0;
  std::array<bool, 2> received{};
  std::vector<nlohmann::json> stats;
  for (std::size_t i = 0; i < decoders.size(); ++i) {
    const auto& station = i == 0 ? config.input.rover : *config.input.base;
    stats.push_back({{"station", i == 0 ? "rover" : "base"}, {"state", "connecting"},
                     {"host", station.tcp->host}, {"port", station.tcp->port},
                     {"data_kind", std::string(to_string(station.data_kind.value_or(DataKind::Unknown)))},
                     {"generation", 0}, {"bytes_received", 0}, {"reconnects", 0}, {"diagnostics", 0},
                     {"diagnostic_counts", nlohmann::json::object()},
                     {"observation_epochs", 0}, {"ephemerides", 0}});
  }
  const auto diagnostics = [&](std::size_t i, const decode::DecodeBatch& batch) {
    stats[i]["diagnostics"] = stats[i]["diagnostics"].get<std::uint64_t>() + batch.diagnostics.size();
    for (const auto& diagnostic : batch.diagnostics) {
      const std::string key(decode::to_string(diagnostic.issue));
      auto& counts = stats[i]["diagnostic_counts"];
      counts[key] = counts.value(key, std::uint64_t{0}) + 1;
    }
  };
  StopSignals stop_signals;
  Receivers receivers(config);
  std::string termination;
  std::uint64_t now = 0;
  while (true) {
    if (termination.empty()) {
      if (signal_stop || (callbacks.stop_requested && callbacks.stop_requested())) termination = "stop_requested";
      else if (config.max_duration_s > 0 && static_cast<double>(receivers.now_ns()) * 1e-9 >= config.max_duration_s) termination = "duration_elapsed";
      if (!termination.empty()) receivers.stop();
    }
    auto packet = receivers.next(now);
    if (!packet) {
      callbacks.tick(now);
      if (!termination.empty()) break;
      continue;
    }
    const auto i = packet->station;
    stats[i]["generation"] = packet->generation;
    if (packet->state == "data") {
      stats[i]["bytes_received"] = stats[i]["bytes_received"].get<std::uint64_t>() + packet->bytes.size();
      auto batch = decoders[i].feed(packet->bytes, {packet->generation, sequences[i]++, now});
      diagnostics(i, batch);
      // Preserve wire order; later ephemerides in a read cannot enter before earlier observations.
      for (const auto& event : batch.ordered_events) {
        ++navigation_sequence;
        if (event.kind == decode::MessageKind::ObservationEpoch) {
          auto epoch = decode::normalize_observations(batch.epochs[event.index]);
          epoch.navigation_cutoff_sequence = navigation_sequence;
          stats[i]["observation_epochs"] = stats[i]["observation_epochs"].get<std::uint64_t>() + 1;
          callbacks.epoch(std::make_shared<const decode::MeasurementEpoch>(std::move(epoch)), now);
        } else if (event.kind == decode::MessageKind::GpsEphemeris || event.kind == decode::MessageKind::BdsEphemeris) {
          auto eph = event.kind == decode::MessageKind::GpsEphemeris ? batch.gps_ephemerides[event.index].ephemeris : batch.bds_ephemerides[event.index];
          eph.source_sequence = navigation_sequence;
          if (!store.has_record(eph.record_id)) {
            store.retain_latest_versions(63);
            store.insert(eph);
            stats[i]["ephemerides"] = stats[i]["ephemerides"].get<std::uint64_t>() + 1;
          }
        }
      }
      stats[i]["state"] = "receiving";
      if (!received[i] || now - last_report[i] >= 250000000ULL) {
        callbacks.transport(stats[i]); last_report[i] = now; received[i] = true;
      }
    } else {
      stats[i]["state"] = packet->state;
      if (packet->state == "connected") stats[i]["reconnects"] = packet->generation - 1;
      if (packet->state == "retrying") {
        diagnostics(i, decoders[i].finish());
        callbacks.reset(now);
        received[i] = false;
      }
      callbacks.transport(stats[i]);
    }
    callbacks.tick(now);
  }
  for (std::size_t i = 0; i < decoders.size(); ++i) {
    diagnostics(i, decoders[i].finish());
    stats[i]["state"] = "stopped";
    callbacks.transport(stats[i]);
  }
  return {{"termination", termination}, {"stations", stats}, {"elapsed_s", static_cast<double>(now) * 1e-9},
          {"navigation_records", store.size()}};
}
}
