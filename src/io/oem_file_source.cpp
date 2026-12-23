#include "rtk/io/oem_file_source.hpp"

#include <algorithm>
#include <stdexcept>

namespace rtk::io {

// ================= RinexFileSource =================

RinexFileSource::RinexFileSource(std::filesystem::path path, decode::StationId station,
                                 std::optional<core::Ecef> explicit_approx)
    : path_(std::move(path)),
      station_(std::move(station)),
      explicit_approx_(std::move(explicit_approx)) {
  if (!std::filesystem::exists(path_)) {
    throw std::runtime_error("RINEX observation file does not exist: " + path_.string());
  }
  file_.open(path_, std::ios::binary);
  if (!file_.is_open()) {
    throw std::runtime_error("Failed to open RINEX observation file: " + path_.string());
  }
  reader_ = std::make_unique<decode::RinexObservationReader>(file_, station_);
}

const decode::StationId& RinexFileSource::station_id() const noexcept {
  return station_;
}

std::optional<core::Ecef> RinexFileSource::approximate_xyz_m() const {
  if (explicit_approx_.has_value()) {
    return explicit_approx_;
  }
  if (reader_ && reader_->header().approximate_xyz_m.has_value()) {
    const auto& approx = *reader_->header().approximate_xyz_m;
    core::Ecef ecef(approx[0], approx[1], approx[2]);
    if (ecef.allFinite() && ecef.norm() > 1000.0) {
      return ecef;
    }
  }
  return std::nullopt;
}

std::shared_ptr<const decode::MeasurementEpoch> RinexFileSource::next_epoch() {
  if (eof_ || !reader_) return nullptr;
  while (auto record = reader_->next()) {
    if (std::holds_alternative<decode::RinexEvent>(*record)) {
      const auto& evt = std::get<decode::RinexEvent>(*record);
      events_.push_back(evt);
      if (evt.flag >= 2) {
        pending_reset_ = true;
      }
      continue;
    }
    if (std::holds_alternative<decode::MeasurementEpoch>(*record)) {
      auto epoch = std::get<decode::MeasurementEpoch>(std::move(*record));
      if (pending_reset_) {
        epoch.receiver_reset = true;
        pending_reset_ = false;
      }
      return std::make_shared<const decode::MeasurementEpoch>(std::move(epoch));
    }
  }
  eof_ = true;
  return nullptr;
}

bool RinexFileSource::is_eof() const noexcept {
  return eof_;
}

// ================= OemFileSource =================

OemFileSource::OemFileSource(std::filesystem::path path, decode::StationId station,
                             navigation::NavigationStore& store,
                             navigation::OrbitCatalog catalog,
                             std::size_t block_size,
                             std::optional<core::Ecef> explicit_approx)
    : path_(std::move(path)),
      station_(std::move(station)),
      store_(store),
      block_size_(std::max<std::size_t>(256, block_size)),
      explicit_approx_(std::move(explicit_approx)),
      decoder_(station_, std::move(catalog)) {
  // decoder_ 跨 pump 调用保留残帧；文件块边界不作为 OEM 帧边界。
  if (!std::filesystem::exists(path_)) {
    throw std::runtime_error("OEM observation file does not exist: " + path_.string());
  }
  file_.open(path_, std::ios::binary);
  if (!file_.is_open()) {
    throw std::runtime_error("Failed to open OEM observation file: " + path_.string());
  }
}

const decode::StationId& OemFileSource::station_id() const noexcept {
  return station_;
}

std::optional<core::Ecef> OemFileSource::approximate_xyz_m() const {
  return explicit_approx_;
}

std::shared_ptr<const decode::MeasurementEpoch> OemFileSource::next_epoch() {
  if (epoch_queue_.empty()) {
    pump_until_epoch();
  }
  if (epoch_queue_.empty()) {
    return nullptr;
  }
  auto front = std::move(epoch_queue_.front());
  epoch_queue_.pop_front();
  return front;
}

bool OemFileSource::is_eof() const noexcept {
  return eof_ && epoch_queue_.empty();
}

void OemFileSource::pump_until_epoch() {
  // 持续读块并消费 DecodeBatch：星历立即写入 NavigationStore，观测历元排队，
  // 直到队列非空或输入结束；因此 next_epoch 不会丢弃同一块中后续帧。
  std::vector<std::uint8_t> buffer(block_size_);
  while (epoch_queue_.empty() && !eof_) {
    file_.read(reinterpret_cast<char*>(buffer.data()), static_cast<std::streamsize>(block_size_));
    if (file_.bad()) {
      throw std::runtime_error("OemFileSource: I/O error while reading OEM file: " + path_.string());
    }
    const std::streamsize bytes_read = file_.gcount();
    if (bytes_read > 0) {
      decode::ChunkStamp stamp{0, chunk_sequence_++, 0};
      auto batch = decoder_.feed({buffer.begin(), buffer.begin() + bytes_read}, stamp);
      total_ephemerides_ += batch.gps_ephemerides.size() + batch.bds_ephemerides.size();
      total_diagnostics_ += batch.diagnostics.size();
      diagnostics_.insert(diagnostics_.end(), batch.diagnostics.begin(), batch.diagnostics.end());
      for (const auto& e : batch.gps_ephemerides) {
        if (!store_.has_record(e.ephemeris.record_id)) {
          store_.insert(e.ephemeris);
        }
      }
      for (const auto& eph : batch.bds_ephemerides) {
        if (!store_.has_record(eph.record_id)) {
          store_.insert(eph);
        }
      }
      for (const auto& raw_epoch : batch.epochs) {
        ++total_epochs_;
        auto norm = decode::normalize_observations(raw_epoch);
        epoch_queue_.push_back(std::make_shared<const decode::MeasurementEpoch>(std::move(norm)));
      }
    }
    if (file_.eof() || bytes_read == 0) {
      eof_ = true;
      auto finish_batch = decoder_.finish();
      total_ephemerides_ += finish_batch.gps_ephemerides.size() + finish_batch.bds_ephemerides.size();
      total_diagnostics_ += finish_batch.diagnostics.size();
      diagnostics_.insert(diagnostics_.end(), finish_batch.diagnostics.begin(), finish_batch.diagnostics.end());
      for (const auto& e : finish_batch.gps_ephemerides) {
        if (!store_.has_record(e.ephemeris.record_id)) {
          store_.insert(e.ephemeris);
        }
      }
      for (const auto& eph : finish_batch.bds_ephemerides) {
        if (!store_.has_record(eph.record_id)) {
          store_.insert(eph);
        }
      }
      for (const auto& raw_epoch : finish_batch.epochs) {
        ++total_epochs_;
        auto norm = decode::normalize_observations(raw_epoch);
        epoch_queue_.push_back(std::make_shared<const decode::MeasurementEpoch>(std::move(norm)));
      }
      break;
    }
  }
}

std::size_t OemFileSource::preload_ephemerides(
    const std::filesystem::path& path,
    decode::StationId station,
    navigation::NavigationStore& store,
    navigation::OrbitCatalog catalog,
    std::size_t block_size) {
  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("OEM file does not exist: " + path.string());
  }
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open OEM file for preload: " + path.string());
  }
  decode::NovatelDecoder dec(std::move(station), std::move(catalog));
  std::vector<std::uint8_t> buffer(std::max<std::size_t>(256, block_size));
  std::uint64_t seq = 0;
  std::size_t count = 0;
  while (file) {
    file.read(reinterpret_cast<char*>(buffer.data()), static_cast<std::streamsize>(buffer.size()));
    if (file.bad()) {
      throw std::runtime_error("OemFileSource: I/O error during preload from: " + path.string());
    }
    const auto size = file.gcount();
    if (size <= 0) break;
    auto batch = dec.feed({buffer.begin(), buffer.begin() + size}, {0, seq++, 0});
    for (const auto& e : batch.gps_ephemerides) {
      if (!store.has_record(e.ephemeris.record_id)) {
        store.insert(e.ephemeris);
        ++count;
      }
    }
    for (const auto& eph : batch.bds_ephemerides) {
      if (!store.has_record(eph.record_id)) {
        store.insert(eph);
        ++count;
      }
    }
  }
  auto finish_batch = dec.finish();
  for (const auto& e : finish_batch.gps_ephemerides) {
    if (!store.has_record(e.ephemeris.record_id)) {
      store.insert(e.ephemeris);
      ++count;
    }
  }
  for (const auto& eph : finish_batch.bds_ephemerides) {
    if (!store.has_record(eph.record_id)) {
      store.insert(eph);
      ++count;
    }
  }
  return count;
}

}  // namespace rtk::io
