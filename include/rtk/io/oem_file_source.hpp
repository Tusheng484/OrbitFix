#pragma once

#include "rtk/io/observation_source.hpp"
#include "rtk/decode/novatel.hpp"
#include "rtk/decode/rinex_observation.hpp"
#include "rtk/navigation/orbit_catalog.hpp"
#include "rtk/navigation/store.hpp"

#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rtk::io {

class RinexFileSource : public IObservationSource {
 public:
  /// 打开 RINEX 观测文件；explicit_approx 优先于文件头近似坐标。
  RinexFileSource(std::filesystem::path path, decode::StationId station,
                  std::optional<core::Ecef> explicit_approx = std::nullopt);

  [[nodiscard]] const decode::StationId& station_id() const noexcept override;
  [[nodiscard]] std::optional<core::Ecef> approximate_xyz_m() const override;
  [[nodiscard]] std::shared_ptr<const decode::MeasurementEpoch> next_epoch() override;
  [[nodiscard]] bool is_eof() const noexcept override;

 private:
  std::filesystem::path path_;
  decode::StationId station_;
  std::optional<core::Ecef> explicit_approx_;
  std::ifstream file_;
  std::unique_ptr<decode::RinexObservationReader> reader_;
  bool eof_ = false;
  bool pending_reset_ = false;
  std::vector<decode::RinexEvent> events_;
};

class OemFileSource : public IObservationSource {
 public:
  /// 以固定大小分块读取 OEM 文件，并把观测/星历分别交给解码器和导航库。
  OemFileSource(std::filesystem::path path, decode::StationId station,
                navigation::NavigationStore& store,
                navigation::OrbitCatalog catalog = {},
                std::size_t block_size = 4096,
                std::optional<core::Ecef> explicit_approx = std::nullopt);

  [[nodiscard]] const decode::StationId& station_id() const noexcept override;
  [[nodiscard]] std::optional<core::Ecef> approximate_xyz_m() const override;
  [[nodiscard]] std::shared_ptr<const decode::MeasurementEpoch> next_epoch() override;
  [[nodiscard]] bool is_eof() const noexcept override;

  [[nodiscard]] std::size_t total_epochs() const noexcept { return total_epochs_; }
  [[nodiscard]] std::size_t total_ephemerides() const noexcept { return total_ephemerides_; }
  [[nodiscard]] std::size_t total_diagnostics() const noexcept { return total_diagnostics_; }
  [[nodiscard]] const std::vector<decode::Diagnostic>& diagnostics() const noexcept {
    return diagnostics_;
  }

  /** 轻量预读 OEM 文件中的星历入库，不缓存观测历元。
   * 用于事后定位 (Postprocess) 模式下确定性预装。
   */
  static std::size_t preload_ephemerides(
      const std::filesystem::path& path,
      decode::StationId station,
      navigation::NavigationStore& store,
      navigation::OrbitCatalog catalog = {},
      std::size_t block_size = 4096);

 private:
  void pump_until_epoch();

  std::filesystem::path path_;
  decode::StationId station_;
  navigation::NavigationStore& store_;
  std::size_t block_size_;
  std::optional<core::Ecef> explicit_approx_;
  std::ifstream file_;
  decode::NovatelDecoder decoder_;
  std::deque<std::shared_ptr<const decode::MeasurementEpoch>> epoch_queue_;
  std::uint64_t chunk_sequence_ = 0;
  bool eof_ = false;
  std::size_t total_epochs_ = 0;
  std::size_t total_ephemerides_ = 0;
  std::size_t total_diagnostics_ = 0;
  std::vector<decode::Diagnostic> diagnostics_;
};

}  // namespace rtk::io
