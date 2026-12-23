#include "rtk/navigation/store.hpp"
#include "rtk/core/time_system.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rtk::navigation {

void NavigationStore::retain_latest_versions(std::size_t count) {
    if (count == 0) throw std::invalid_argument("Navigation retention must be positive");
    for (auto& entry : records_) {
        auto& versions = entry.second;
        if (versions.size() > count) versions.erase(versions.begin(), versions.end() - static_cast<std::ptrdiff_t>(count));
    }
}

NavigationStore::NavigationStore(std::size_t versions_per_satellite, std::size_t max_satellites)
    : versions_per_satellite_(versions_per_satellite), max_satellites_(max_satellites) {
    if (versions_per_satellite == 0 || max_satellites == 0) {
        throw std::invalid_argument("NavigationStore capacities must be positive");
    }
}
void NavigationStore::insert(const BroadcastEphemeris& ephemeris) {
    // 先验证内容和来源身份，再检查容量；任何失败都不会修改已有快照。
    validate_ephemeris(ephemeris);
    if (ephemeris.record_id.empty() || ephemeris.source.empty() || ephemeris.supported_signals.empty()) {
        throw std::invalid_argument("Stored ephemeris requires identity, source and supported signals");
    }
    for (const auto& signal : ephemeris.supported_signals) {
        if (signal.constellation() != ephemeris.satellite.constellation()) {
            throw std::invalid_argument("Ephemeris signal and satellite constellation mismatch");
        }
    }
    for (const auto& satellite_records : records_) {
        for (const auto& record : satellite_records.second) {
            if (record->record_id == ephemeris.record_id) {
                throw std::invalid_argument("Duplicate ephemeris record_id; deduplicate at the decoder boundary");
            }
        }
    }
    const auto found = records_.find(ephemeris.satellite);
    if ((found == records_.end() && records_.size() >= max_satellites_) ||
        (found != records_.end() && found->second.size() >= versions_per_satellite_)) {
        throw std::length_error("NavigationStore capacity exceeded");
    }
    auto snapshot = std::make_shared<const BroadcastEphemeris>(ephemeris);
    if (found == records_.end()) {
        records_.emplace(ephemeris.satellite,
            std::vector<std::shared_ptr<const BroadcastEphemeris>>{std::move(snapshot)});
    } else {
        found->second.push_back(std::move(snapshot));
    }
}
EphemerisSelection NavigationStore::select(const core::SatelliteId& satellite,
                                          const core::SignalId& signal,
                                          const core::GnssTime& transmit_time,
                                          const core::GnssTime& available_before,
                                          std::uint64_t max_source_sequence) const {
    if (satellite.constellation() != signal.constellation()) {
        throw std::invalid_argument("Selection signal and satellite constellation mismatch");
    }
    EphemerisSelection result;
    const auto found = records_.find(satellite);
    if (found == records_.end()) return result;
    result.status = SelectionStatus::NoEligibleEphemeris;
    // 以 toe 的时间距离为主键；同距离优先较新的可用事件、较大的来源序号，
    // 最后用 record_id 保证完全确定的结果。
    double best_distance = std::numeric_limits<double>::infinity();
    for (const auto& record : found->second) {
        if (std::find(record->supported_signals.begin(), record->supported_signals.end(), signal) == record->supported_signals.end()) {
            ++result.rejected.signal;
            continue;
        }
        // available_at 是记录进入解算链的事件时刻，必须不晚于调用方给出的信息截止点。
        if (record->available_at > available_before || record->source_sequence > max_source_sequence) {
            ++result.rejected.not_available;
            continue;
        }
        if (record->health != Health::Healthy) {
            ++result.rejected.health;
            continue;
        }
        const double distance = std::abs(core::seconds_between(transmit_time, record->toe));
        const double clock_distance = std::abs(core::seconds_between(transmit_time, record->toc));
        const double half_span = ephemeris_half_span_s(*record);
        if (distance > half_span || clock_distance > half_span) {
            ++result.rejected.expired;
            continue;
        }
        const auto& best = result.ephemeris;
        const bool better_tie = best && distance == best_distance &&
            (record->available_at > best->available_at ||
             (record->available_at == best->available_at &&
              (record->source_sequence > best->source_sequence ||
               (record->source_sequence == best->source_sequence && record->record_id < best->record_id))));
        if (!best || distance < best_distance || better_tie) {
            result.ephemeris = record;
            best_distance = distance;
            result.status = SelectionStatus::Selected;
        }
    }
    return result;
}
EphemerisSelection NavigationStore::select_common(const core::SatelliteId& satellite,
                                                 const core::SignalId& signal,
                                                 const core::GnssTime& base_transmit_time,
                                                 const core::GnssTime& rover_transmit_time,
                                                 const core::GnssTime& available_before,
                                                 std::uint64_t max_source_sequence) const {
    if (satellite.constellation() != signal.constellation()) {
        throw std::invalid_argument("Selection signal and satellite constellation mismatch");
    }
    EphemerisSelection result;
    const auto found = records_.find(satellite);
    if (found == records_.end()) return result;
    result.status = SelectionStatus::NoEligibleEphemeris;
    // 双站选择以同一记录同时覆盖两个发射时刻为硬条件，评分取两站中较大的 toe 距离。
    double best_distance = std::numeric_limits<double>::infinity();
    for (const auto& record : found->second) {
        if (std::find(record->supported_signals.begin(), record->supported_signals.end(), signal) == record->supported_signals.end()) {
            ++result.rejected.signal;
            continue;
        }
        // available_at 和 source_sequence 共同构成信息截止门槛，避免未来记录泄露到当前解算。
        if (record->available_at > available_before || record->source_sequence > max_source_sequence) {
            ++result.rejected.not_available;
            continue;
        }
        if (record->health != Health::Healthy) {
            ++result.rejected.health;
            continue;
        }
        const double base_toe_distance = std::abs(core::seconds_between(base_transmit_time, record->toe));
        const double base_toc_distance = std::abs(core::seconds_between(base_transmit_time, record->toc));
        const double rover_toe_distance = std::abs(core::seconds_between(rover_transmit_time, record->toe));
        const double rover_toc_distance = std::abs(core::seconds_between(rover_transmit_time, record->toc));
        const double half_span = ephemeris_half_span_s(*record);
        if (base_toe_distance > half_span || base_toc_distance > half_span ||
            rover_toe_distance > half_span || rover_toc_distance > half_span) {
            ++result.rejected.expired;
            continue;
        }
        const double distance = std::max(base_toe_distance, rover_toe_distance);
        const auto& best = result.ephemeris;
        const bool better_tie = best && distance == best_distance &&
            (record->available_at > best->available_at ||
             (record->available_at == best->available_at &&
              (record->source_sequence > best->source_sequence ||
               (record->source_sequence == best->source_sequence && record->record_id < best->record_id))));
        if (!best || distance < best_distance || better_tie) {
            result.ephemeris = record;
            best_distance = distance;
            result.status = SelectionStatus::Selected;
        }
    }
    return result;
}
std::size_t NavigationStore::size() const noexcept {
    std::size_t count = 0;
    for (const auto& record : records_) count += record.second.size();
    return count;
}
bool NavigationStore::has_record(const std::string& record_id) const noexcept {
    for (const auto& satellite_records : records_) {
        for (const auto& record : satellite_records.second) {
            if (record->record_id == record_id) {
                return true;
            }
        }
    }
    return false;
}

}  // 命名空间 rtk::navigation
