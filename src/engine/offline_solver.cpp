#include "rtk/engine/offline_solver.hpp"
#include "rtk/core/time_system.hpp"
#include "rtk/decode/novatel.hpp"
#include "rtk/decode/rinex_navigation.hpp"
#include "rtk/decode/rinex_observation.hpp"
#include "rtk/engine/epoch_processor.hpp"
#include "rtk/engine/solution_writer.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/engine/tcp_stream.hpp"
#include "rtk/io/oem_file_source.hpp"
#include "rtk/io/preparation_writer.hpp"
#include "rtk/sync/epoch_pairer.hpp"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <set>
#include <vector>

namespace rtk::engine {

using namespace rtk::estimation;

namespace {

void load_navigation_files(
    const std::vector<std::string>& nav_files,
    navigation::NavigationStore& store,
    const navigation::OrbitCatalog& catalog, bool realtime = false) {
  // 导航文件按配置顺序读入共享库；规范化路径去重，保证同一星历不会因重复参数重复加载。
  std::set<std::string> loaded_canonical;

  for (const auto& file_str : nav_files) {
    std::filesystem::path p(file_str);
    if (!std::filesystem::exists(p)) {
      throw std::runtime_error("Navigation file does not exist: " + file_str);
    }
    const std::string canon = std::filesystem::canonical(p).string();
    if (loaded_canonical.count(canon)) {
      // 重复源文件禁止重复加载
      continue;
    }
    loaded_canonical.insert(canon);

    std::ifstream input(p, std::ios::binary);
    if (!input.is_open()) {
      throw std::runtime_error("Failed to open navigation file: " + file_str);
    }

    if (p.extension() == ".oem") {
      decode::NovatelDecoder decoder({decode::StationRole::Base, file_str}, catalog);
      std::vector<std::uint8_t> block(4096);
      std::uint64_t seq = 0;
      while (input) {
        input.read(reinterpret_cast<char*>(block.data()), static_cast<std::streamsize>(block.size()));
        const auto size = input.gcount();
        if (size <= 0) break;
        const auto batch = decoder.feed({block.begin(), block.begin() + size}, {0, seq++, 0});
        for (auto e : batch.gps_ephemerides) {
          if (realtime) e.ephemeris.source_sequence = 0;
          if (!store.has_record(e.ephemeris.record_id)) {
            store.insert(e.ephemeris);
          }
        }
        for (auto eph : batch.bds_ephemerides) {
          if (realtime) eph.source_sequence = 0;
          if (!store.has_record(eph.record_id)) {
            store.insert(eph);
          }
        }
      }
    } else {
      decode::RinexNavigationReader reader(input, {decode::StationRole::Base, file_str}, catalog);
      while (auto record = reader.next()) {
        if (record->ephemeris.has_value()) {
          if (realtime) record->ephemeris->source_sequence = 0;
          if (!store.has_record(record->ephemeris->record_id)) {
            store.insert(*record->ephemeris);
          }
        }
      }
    }
  }
}

class Sha256 {
 public:
  Sha256() { reset(); }

  void reset() {
    state_[0] = 0x6a09e667;
    state_[1] = 0xbb67ae85;
    state_[2] = 0x3c6ef372;
    state_[3] = 0xa54ff53a;
    state_[4] = 0x510e527f;
    state_[5] = 0x9b05688c;
    state_[6] = 0x1f83d9ab;
    state_[7] = 0x5be0cd19;
    count_ = 0;
    buffer_len_ = 0;
  }

  void update(const std::uint8_t* data, std::size_t len) {
    for (std::size_t i = 0; i < len; ++i) {
      buffer_[buffer_len_++] = data[i];
      if (buffer_len_ == 64) {
        transform(buffer_.data());
        count_ += 512;
        buffer_len_ = 0;
      }
    }
  }

  std::string finalize() {
    count_ += buffer_len_ * 8;
    buffer_[buffer_len_++] = 0x80;
    if (buffer_len_ > 56) {
      while (buffer_len_ < 64) buffer_[buffer_len_++] = 0;
      transform(buffer_.data());
      buffer_len_ = 0;
    }
    while (buffer_len_ < 56) buffer_[buffer_len_++] = 0;
    for (int i = 7; i >= 0; --i) {
      buffer_[56 + (7 - i)] = static_cast<std::uint8_t>((count_ >> (i * 8)) & 0xFF);
    }
    transform(buffer_.data());

    std::ostringstream oss;
    for (std::uint32_t val : state_) {
      oss << std::hex << std::setfill('0') << std::setw(8) << val;
    }
    return oss.str();
  }

 private:
  static constexpr std::uint32_t K[64] = {
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
      0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
      0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
      0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
      0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
      0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
      0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
      0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
  };

  static std::uint32_t rotr(std::uint32_t x, std::uint32_t n) { return (x >> n) | (x << (32 - n)); }

  void transform(const std::uint8_t* chunk) {
    std::uint32_t w[64];
    for (std::size_t i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(chunk[i * 4]) << 24) |
             (static_cast<std::uint32_t>(chunk[i * 4 + 1]) << 16) |
             (static_cast<std::uint32_t>(chunk[i * 4 + 2]) << 8) |
             (static_cast<std::uint32_t>(chunk[i * 4 + 3]));
    }
    for (std::size_t i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
    std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];

    for (std::size_t i = 0; i < 64; ++i) {
      const std::uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t temp1 = h + S1 + ch + K[i] + w[i];
      const std::uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t temp2 = S0 + maj;

      h = g;
      g = f;
      f = e;
      e = d + temp1;
      d = c;
      c = b;
      b = a;
      a = temp1 + temp2;
    }

    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
    state_[5] += f;
    state_[6] += g;
    state_[7] += h;
  }

  std::array<std::uint32_t, 8> state_{};
  std::array<std::uint8_t, 64> buffer_{};
  std::size_t buffer_len_ = 0;
  std::uint64_t count_ = 0;
};

std::string compute_file_sha256(const std::filesystem::path& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f.is_open()) return "";
  Sha256 sha;
  std::vector<std::uint8_t> buf(65536);
  while (f) {
    f.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    const auto count = f.gcount();
    if (count <= 0) break;
    sha.update(buf.data(), static_cast<std::size_t>(count));
  }
  return sha.finalize();
}

}  // namespace

int solve_file(const std::filesystem::path& config_path, const SolveOutputOptions& options) {
  auto reporter = std::make_unique<SolveReporter>(options.console_output_override.value_or(true), options.events, std::cerr, std::cout);
  const auto run = [&]() -> int {
  // 离线调度采用“读入—解码—按时间配对—解算—提交输出”的流水线，
  // 导航库在观测消费前完成预载，避免结果依赖文件读取交错顺序。
  try {
    if (!std::filesystem::exists(config_path)) {
      std::cerr << "Configuration file does not exist: " << config_path << "\n";
      return 1;
    }

    std::ifstream cfg_in(config_path, std::ios::binary);
    if (!cfg_in.is_open()) {
      std::cerr << "Failed to open configuration file: " << config_path << "\n";
      return 1;
    }

    nlohmann::json cfg_json;
    std::string config_sha256;
    try {
      // 对实际解析的字节做摘要，避免长时间运行后配置已被修改。
      const std::string bytes{std::istreambuf_iterator<char>(cfg_in), std::istreambuf_iterator<char>()};
      cfg_json = nlohmann::json::parse(bytes);
      Sha256 hash;
      hash.update(reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size());
      config_sha256 = hash.finalize();
    } catch (const std::exception& e) {
      std::cerr << "Malformed JSON in configuration file: " << e.what() << "\n";
      return 1;
    }

    SolveConfig config = parse_solve_config(cfg_json, config_path.parent_path());
    reporter = std::make_unique<SolveReporter>(options.console_output_override.value_or(config.output.console_output), options.events, std::cerr, std::cout);

    // 若启用了准备态导出，补齐默认路径
    if (config.output.preparation.enabled) {
      auto& prep_cfg = config.output.preparation;
      if (prep_cfg.schema_version.empty()) {
        prep_cfg.schema_version = "1.0.0";
      }
      std::filesystem::path sol_path(config.output.solution_file);
      std::filesystem::path out_dir = sol_path.parent_path();
      if (out_dir.empty()) out_dir = ".";
      const auto stem = sol_path.stem().string();

      if (!prep_cfg.base_observations_file.has_value() || prep_cfg.base_observations_file->empty()) {
        prep_cfg.base_observations_file = (out_dir / (stem + "-base-obs.jsonl")).string();
      }
      if (!prep_cfg.rover_observations_file.has_value() || prep_cfg.rover_observations_file->empty()) {
        prep_cfg.rover_observations_file = (out_dir / (stem + "-rover-obs.jsonl")).string();
      }
      if (!prep_cfg.prepared_epochs_file.has_value() || prep_cfg.prepared_epochs_file->empty()) {
        prep_cfg.prepared_epochs_file = (out_dir / (stem + "-prepared.jsonl")).string();
      }
      if (!prep_cfg.summary_file.has_value() || prep_cfg.summary_file->empty()) {
        prep_cfg.summary_file = (out_dir / (stem + "-prep-summary.json")).string();
      }
    }

    // 在触碰任何输出文件前，严格校验输入与输出路径别名冲突（R07）
    validate_io_paths(config, config_path);
    const bool realtime = config.input.rover.tcp.has_value();
    if (realtime && !config.output.overwrite && config.output.summary_file &&
        std::filesystem::exists(*config.output.summary_file)) {
      throw std::invalid_argument("Solution summary already exists and overwrite is false: " + *config.output.summary_file);
    }
    if (options.stop_file) {
      if (!realtime) throw std::invalid_argument("--stop-file requires TCP input");
      if (std::filesystem::exists(*options.stop_file)) throw std::invalid_argument("Stop file must not already exist");
      auto paths = config;
      paths.input.navigation.push_back(options.stop_file->string());
      validate_io_paths(paths, config_path);
    }
    reporter->started(config.config_digest);
    reporter->phase("loading_navigation");

    // 0. 加载 BDS 轨道分类元数据
    navigation::OrbitCatalog catalog;
    if (config.input.bds_orbit_catalog.has_value()) {
      std::ifstream cat_file(*config.input.bds_orbit_catalog);
      if (!cat_file.is_open()) {
        std::cerr << "Failed to open explicit BDS orbit catalog: " << *config.input.bds_orbit_catalog << "\n";
        return 1;
      }
      try {
        catalog = navigation::OrbitCatalog::read(cat_file);
      } catch (const std::exception& e) {
        std::cerr << "Failed to parse BDS orbit catalog '" << *config.input.bds_orbit_catalog << "': " << e.what() << "\n";
        return 1;
      }
    } else {
      const std::vector<std::filesystem::path> candidate_catalogs = {
          config_path.parent_path() / "bds-orbits.txt",
          config_path.parent_path() / "config" / "bds-orbits.txt"
      };
      for (const auto& cat_path : candidate_catalogs) {
        if (!cat_path.empty() && std::filesystem::exists(cat_path)) {
          std::ifstream cat_file(cat_path);
          if (cat_file.is_open()) {
            try {
              catalog = navigation::OrbitCatalog::read(cat_file);
              config.input.bds_orbit_catalog = cat_path.lexically_normal().generic_string();
              break;
            } catch (const std::exception& e) {
              std::cerr << "Failed to parse orbit catalog '" << cat_path.string() << "': " << e.what() << "\n";
              return 1;
            }
          }
        }
      }
    }

    // 1. 初始化显式有界导航存储 (每星 4096 版本，最大 128 颗卫星) 并预加载导航
    navigation::NavigationStore store(4096, 128);
    try {
      load_navigation_files(config.input.navigation, store, catalog, realtime);
    } catch (const std::length_error& e) {
      std::cerr << "NavigationStore capacity exceeded: " << e.what() << "\n";
      return 1;
    } catch (const std::exception& e) {
      std::cerr << "Failed loading navigation files: " << e.what() << "\n";
      return 1;
    }

    // 若输入为 OEM 格式，在事后模式下预装其内嵌星历
    try {
      if (!realtime && config.input.rover.format == InputFormat::NovatelOemBinary) {
        io::OemFileSource::preload_ephemerides(
            config.input.rover.path,
            decode::StationId{decode::StationRole::Rover, config.input.rover.station_id},
            store, catalog, config.input.oem_block_size);
      }
      if (!realtime && config.input.base.has_value() && config.input.base->format == InputFormat::NovatelOemBinary) {
        io::OemFileSource::preload_ephemerides(
            config.input.base->path,
            decode::StationId{decode::StationRole::Base, config.input.base->station_id},
            store, catalog, config.input.oem_block_size);
      }
    } catch (const std::exception& e) {
      std::cerr << "Failed preloading OEM ephemerides: " << e.what() << "\n";
      return 1;
    }

    // 2. 初始化历元配对器与输出写入器
    sync::EpochPairer pairer(config);
    SolutionWriter writer(config.output);
    std::optional<SolutionWriter> shadow;
    if (config.ambiguity.options.subset_mode == ambiguity::SubsetMode::Shadow) {
      auto output = config.output;
      output.solution_file += ".shadow.jsonl";
      output.format = "jsonl";
      shadow.emplace(output);
    }

    // 3. 构造统一测站观测源
    std::unique_ptr<io::IObservationSource> rover_source;
    try {
      if (realtime) {
        // Socket receivers are started only after the output and processor are ready.
      } else if (config.input.rover.format == InputFormat::NovatelOemBinary) {
        rover_source = std::make_unique<io::OemFileSource>(
            config.input.rover.path,
            decode::StationId{decode::StationRole::Rover, config.input.rover.station_id},
            store, catalog, config.input.oem_block_size, config.input.rover.approximate_xyz_m);
      } else {
        rover_source = std::make_unique<io::RinexFileSource>(
            config.input.rover.path,
            decode::StationId{decode::StationRole::Rover, config.input.rover.station_id},
            config.input.rover.approximate_xyz_m);
      }
    } catch (const std::exception& e) {
      std::cerr << "Cannot open rover observation source: " << e.what() << "\n";
      return 1;
    }

    std::unique_ptr<io::IObservationSource> base_source;
    if (!realtime && config.input.base.has_value() && !config.input.base->empty()) {
      try {
        if (config.input.base->format == InputFormat::NovatelOemBinary) {
          base_source = std::make_unique<io::OemFileSource>(
              config.input.base->path,
              decode::StationId{decode::StationRole::Base, config.input.base->station_id},
              store, catalog, config.input.oem_block_size, config.input.base->approximate_xyz_m);
        } else {
          base_source = std::make_unique<io::RinexFileSource>(
              config.input.base->path,
              decode::StationId{decode::StationRole::Base, config.input.base->station_id},
              config.input.base->approximate_xyz_m);
        }
      } catch (const std::exception& e) {
        std::cerr << "Cannot open base observation source: " << e.what() << "\n";
        return 1;
      }
    }

    // 4. 离线调度循环与虚拟时钟推进
    std::optional<core::GnssTime> t0;
    std::uint64_t last_arrival_ns = 0;

    auto compute_arrival_ns = [&](const core::GnssTime& t) -> std::uint64_t {
      if (!t0.has_value()) {
        t0 = t;
        return 0;
      }
      const double dt_s = core::seconds_between(t, *t0);
      if (dt_s < 0.0) return last_arrival_ns;
      return static_cast<std::uint64_t>(dt_s * 1e9);
    };

    EpochProcessor processor(config, store);
    if (config.base_station.has_value() &&
        config.base_station->arp_ecef_m.allFinite() &&
        config.base_station->arp_ecef_m.norm() > 1000.0) {
      processor.set_base_seed(config.base_station->arp_ecef_m);
    } else if (base_source && base_source->approximate_xyz_m().has_value()) {
      processor.set_base_seed(*base_source->approximate_xyz_m());
    }

    if (config.input.rover.approximate_xyz_m.has_value()) {
      processor.set_rover_seed(*config.input.rover.approximate_xyz_m);
    } else if (rover_source && rover_source->approximate_xyz_m().has_value()) {
      processor.set_rover_seed(*rover_source->approximate_xyz_m());
    } else if (config.base_station.has_value() &&
               config.base_station->arp_ecef_m.allFinite() &&
               config.base_station->arp_ecef_m.norm() > 1000.0) {
      // 在流动站无头部初值时，允许基准站已知初值作为短基线初值参考
      processor.set_rover_seed(config.base_station->arp_ecef_m);
    }

    std::size_t total_solutions = 0;
    std::size_t fixed_count = 0;
    std::size_t float_count = 0;
    std::size_t dgnss_count = 0;
    std::size_t spp_count = 0;
    std::size_t invalid_count = 0;

    std::unique_ptr<io::PreparationWriter> prep_writer;
    std::size_t total_rover_read = 0;
    std::size_t total_base_read = 0;
    std::size_t total_prepared_epochs = 0;
    std::size_t dual_spp_success_count = 0;
    std::map<std::string, std::size_t> common_dist;

    if (config.output.preparation.enabled) {
      prep_writer = std::make_unique<io::PreparationWriter>(config.output.preparation);
    }

    auto process_outcomes = [&](const std::vector<sync::PairOutcome>& outcomes) {
      for (const auto& outcome : outcomes) {
        if (std::holds_alternative<sync::UnpairedBase>(outcome)) {
          // 独立审计通道：未配对基站贯穿至弧跟踪器，不强迫生成流动站定位解
          processor.process(outcome);
          continue;
        }
        ++total_solutions;
        const auto res = processor.process(outcome);
        if (res.solution.status == SolutionStatus::Fixed) {
          ++fixed_count;
        } else if (res.solution.status == SolutionStatus::Float) {
          ++float_count;
        } else if (res.solution.status == SolutionStatus::Dgnss) {
          ++dgnss_count;
        } else if (res.solution.status == SolutionStatus::Spp) {
          ++spp_count;
        } else {
          ++invalid_count;
        }
        if (shadow) {
          auto record = processor.shadow_diagnostics();
          record["time"] = {{"seconds", res.solution.time.seconds()},
                            {"nanoseconds", res.solution.time.nanoseconds()}};
          record["legacy_reason"] = res.solution.fix_reason;
          shadow->write_json(record);
        }
        writer.write(res.solution);
        reporter->solution(total_solutions, res.solution);

        if (prep_writer && res.prepared.has_value()) {
          ++total_prepared_epochs;
          if (res.prepared->status == PreparationStatus::Complete) {
            ++dual_spp_success_count;
          }
          prep_writer->write_prepared_epoch(*res.prepared, total_prepared_epochs,
                                            res.matrix_audit);
          const auto n_common = res.prepared->common_satellites.size();
          std::string bucket;
          if (n_common == 0) bucket = "0";
          else if (n_common <= 3) bucket = "1-3";
          else if (n_common <= 6) bucket = "4-6";
          else if (n_common <= 9) bucket = "7-9";
          else bucket = "10+";
          ++common_dist[bucket];
        }
      }
    };

    reporter->phase("solving");
    nlohmann::json transport_summary;
    if (realtime) {
      TcpStreamCallbacks callbacks;
      callbacks.epoch = [&](std::shared_ptr<const decode::MeasurementEpoch> epoch, std::uint64_t now) {
        last_arrival_ns = now;
        if (epoch->station.role == decode::StationRole::Rover) {
          ++total_rover_read;
          if (prep_writer) prep_writer->write_rover_observation(*epoch);
        } else {
          ++total_base_read;
          if (prep_writer) prep_writer->write_base_observation(*epoch);
        }
        process_outcomes(pairer.push(std::move(epoch), now));
      };
      callbacks.tick = [&](std::uint64_t now) {
        last_arrival_ns = now;
        process_outcomes(pairer.advance(now));
      };
      callbacks.reset = [&](std::uint64_t now) {
        // Resolve all pre-disconnect input, then cut both stations' filter continuity.
        // Unmatched old epochs cannot pair with any subsequently received epoch.
        auto pending = pairer.finish(now);
        for (auto& outcome : pending) {
          if (auto* rover = std::get_if<sync::Unpaired>(&outcome)) rover->reason = Reason::Reset;
          if (auto* base = std::get_if<sync::UnpairedBase>(&outcome)) base->reason = Reason::Reset;
        }
        process_outcomes(pending);
        processor.reset();
      };
      callbacks.transport = [&](const nlohmann::json& state) { reporter->transport(state); };
      callbacks.stop_requested = [&] {
        return (options.stop_requested && options.stop_requested()) ||
               (options.stop_file && std::filesystem::exists(*options.stop_file));
      };
      transport_summary = run_tcp_stream(config, store, catalog, callbacks);
    } else {
    auto curr_rover = rover_source->next_epoch();
    if (curr_rover && prep_writer) {
      ++total_rover_read;
      prep_writer->write_rover_observation(*curr_rover);
    }
    auto curr_base = base_source ? base_source->next_epoch() : nullptr;
    if (curr_base && prep_writer) {
      ++total_base_read;
      prep_writer->write_base_observation(*curr_base);
    }

    while (curr_rover || curr_base) {
      if (curr_rover && curr_base) {
        const double dt = core::seconds_between(curr_rover->time, curr_base->time);
        if (std::abs(dt) < 1e-4) {
          // 同刻两端：先投递同刻两端，再推进
          const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_rover->time));
          last_arrival_ns = arr;
          process_outcomes(pairer.push(curr_base, arr));
          process_outcomes(pairer.push(curr_rover, arr));
          process_outcomes(pairer.advance(arr));
          curr_base = base_source->next_epoch();
          if (curr_base && prep_writer) {
            ++total_base_read;
            prep_writer->write_base_observation(*curr_base);
          }
          curr_rover = rover_source->next_epoch();
          if (curr_rover && prep_writer) {
            ++total_rover_read;
            prep_writer->write_rover_observation(*curr_rover);
          }
        } else if (dt < 0.0) {
          // Rover 较早
          const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_rover->time));
          last_arrival_ns = arr;
          process_outcomes(pairer.push(curr_rover, arr));
          process_outcomes(pairer.advance(arr));
          curr_rover = rover_source->next_epoch();
          if (curr_rover && prep_writer) {
            ++total_rover_read;
            prep_writer->write_rover_observation(*curr_rover);
          }
        } else {
          // Base 较早
          const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_base->time));
          last_arrival_ns = arr;
          process_outcomes(pairer.push(curr_base, arr));
          process_outcomes(pairer.advance(arr));
          curr_base = base_source->next_epoch();
          if (curr_base && prep_writer) {
            ++total_base_read;
            prep_writer->write_base_observation(*curr_base);
          }
        }
      } else if (curr_rover) {
        const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_rover->time));
        last_arrival_ns = arr;
        process_outcomes(pairer.push(curr_rover, arr));
        process_outcomes(pairer.advance(arr));
        curr_rover = rover_source->next_epoch();
        if (curr_rover && prep_writer) {
          ++total_rover_read;
          prep_writer->write_rover_observation(*curr_rover);
        }
      } else {
        const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_base->time));
        last_arrival_ns = arr;
        process_outcomes(pairer.push(curr_base, arr));
        process_outcomes(pairer.advance(arr));
        curr_base = base_source->next_epoch();
        if (curr_base && prep_writer) {
          ++total_base_read;
          prep_writer->write_base_observation(*curr_base);
        }
      }
    }

    }
    // 5. 冲刷定案所有剩余流动站
    const std::uint64_t final_now_ns = last_arrival_ns + 10000000000ULL;
    process_outcomes(pairer.finish(final_now_ns));

    // 6. 安全提交文件
    reporter->phase("finalizing");
    writer.finalize();
    if (shadow) shadow->finalize();

    if (prep_writer) {
      io::PreparationSummary prep_summary;
      prep_summary.status = "completed";
      prep_summary.total_base_epochs_read = total_base_read;
      prep_summary.total_rover_epochs_read = total_rover_read;
      prep_summary.paired_epochs = total_prepared_epochs;
      prep_summary.unpaired_epochs = (total_solutions > total_prepared_epochs) ? (total_solutions - total_prepared_epochs) : 0;
      prep_summary.unpaired_base_epochs = pairer.statistics().base_unpaired_count;
      prep_summary.dual_spp_success_count = dual_spp_success_count;
      prep_summary.common_satellites_distribution = common_dist;
      prep_summary.sync_stats = pairer.statistics();
      prep_summary.config_digest = config.config_digest;
      prep_summary.rover_data_kind = config.input.rover.data_kind ? std::string(to_string(*config.input.rover.data_kind)) : "unknown";
      prep_summary.base_data_kind = (config.input.base && config.input.base->data_kind) ? std::string(to_string(*config.input.base->data_kind)) : "unknown";
      prep_writer->write_summary(prep_summary);
      prep_writer->finalize();
    }

    if (config.output.summary_file.has_value() && !config.output.summary_file->empty()) {
      const auto& sum_path = *config.output.summary_file;
      nlohmann::json sol_sum = {
          {"schema_version", "1.0.0"},
          {"status", "completed"},
          {"config_digest", config.config_digest},
          {"config_sha256", config_sha256},
          {"runtime_output", reporter->runtime_output()},
          {"solution_file", config.output.solution_file},
          {"format", config.output.format},
          {"estimator", std::string(to_string(config.estimator))},
          {"mode", std::string(to_string(config.mode))},
          {"data_kind", {
              {"rover", config.input.rover.data_kind ? std::string(to_string(*config.input.rover.data_kind)) : "unknown"},
              {"base", (config.input.base && config.input.base->data_kind) ? std::string(to_string(*config.input.base->data_kind)) : "unknown"}
          }},
          {"stations", {
              {"rover", config.input.rover.station_id},
              {"base", config.input.base ? config.input.base->station_id : ""}
          }},
          {"statistics", {
              {"total_epochs", total_solutions},
              {"fixed_solutions", fixed_count},
              {"float_solutions", float_count},
              {"dgnss_solutions", dgnss_count},
              {"spp_solutions", spp_count},
              {"invalid_solutions", invalid_count}
          }},
          {"sync_statistics", {
              {"rover_read_count", pairer.statistics().rover_read_count},
              {"rover_paired_count", pairer.statistics().rover_paired_count},
              {"rover_unpaired_count", pairer.statistics().rover_unpaired_count},
              {"rover_duplicate_count", pairer.statistics().rover_duplicate_count},
              {"rover_conflict_count", pairer.statistics().rover_conflict_count},
              {"rover_evicted_count", pairer.statistics().rover_evicted_count},
              {"rover_conserved", pairer.statistics().rover_conserved()},
              {"base_read_count", pairer.statistics().base_read_count},
              {"base_paired_count", pairer.statistics().base_paired_count},
              {"base_unpaired_count", pairer.statistics().base_unpaired_count},
              {"base_duplicate_count", pairer.statistics().base_duplicate_count},
              {"base_conflict_count", pairer.statistics().base_conflict_count},
              {"base_evicted_count", pairer.statistics().base_evicted_count},
              {"base_conserved", pairer.statistics().base_conserved()}
          }}
      };

      nlohmann::json inputs_arr = nlohmann::json::array();
      if (!config.input.rover.path.empty()) {
        inputs_arr.push_back({
            {"role", "rover"},
            {"path", config.input.rover.path},
            {"format", std::string(to_string(config.input.rover.format))},
            {"data_kind", config.input.rover.data_kind ? std::string(to_string(*config.input.rover.data_kind)) : "unknown"},
            {"sha256", compute_file_sha256(config.input.rover.path)}
        });
      }
      if (config.input.base.has_value() && !config.input.base->path.empty()) {
        inputs_arr.push_back({
            {"role", "base"},
            {"path", config.input.base->path},
            {"format", std::string(to_string(config.input.base->format))},
            {"data_kind", config.input.base->data_kind ? std::string(to_string(*config.input.base->data_kind)) : "unknown"},
            {"sha256", compute_file_sha256(config.input.base->path)}
        });
      }
      for (const auto& nav : config.input.navigation) {
        inputs_arr.push_back({
            {"role", "navigation"}, {"path", nav}, {"sha256", compute_file_sha256(nav)}
        });
      }
      if (config.input.bds_orbit_catalog.has_value() && !config.input.bds_orbit_catalog->empty()) {
        inputs_arr.push_back({
            {"role", "bds_orbit_catalog"},
            {"path", *config.input.bds_orbit_catalog},
            {"sha256", compute_file_sha256(*config.input.bds_orbit_catalog)}
        });
      }
      sol_sum["input_files"] = inputs_arr;
      if (realtime) {
        sol_sum["transport"] = transport_summary;
        sol_sum["termination"] = transport_summary.at("termination");
      }

      if (std::filesystem::path(sum_path).has_parent_path()) {
        std::filesystem::create_directories(std::filesystem::path(sum_path).parent_path());
      }
      std::ofstream sum_ofs(sum_path);
      if (!sum_ofs.is_open()) throw std::runtime_error("Cannot open solution summary: " + sum_path);
      sum_ofs << sol_sum.dump(2) << '\n';
      sum_ofs.flush();
      if (!sum_ofs) throw std::runtime_error("Failed writing solution summary: " + sum_path);
      sum_ofs.close();
      if (sum_ofs.fail()) throw std::runtime_error("Failed closing solution summary: " + sum_path);
    }

    nlohmann::json completed{
        {"status", "completed"},
        {"solution_file", config.output.solution_file},
        {"summary_file", config.output.summary_file ? *config.output.summary_file : ""},
        {"config_digest", config.config_digest},
          {"runtime_output", reporter->runtime_output()},
        {"total_epochs", total_solutions},
        {"fixed_solutions", fixed_count},
        {"float_solutions", float_count},
        {"dgnss_solutions", dgnss_count},
        {"spp_solutions", spp_count},
        {"invalid_solutions", invalid_count}
    };
    if (realtime) {
      completed["transport"] = transport_summary;
      completed["termination"] = transport_summary.at("termination");
    }
    reporter->completed(completed);

    return 0;
  } catch (const std::exception& e) {
    std::cerr << "solve_file failed: " << e.what() << "\n";
    return 1;
  }
  };
  const int result = run();
  if (result != 0) reporter->failed("solve_file failed; see stderr diagnostic");
  return result;
}

int prepare_file(const std::filesystem::path& config_path) {
  // 准备模式复用输入和配对流水线，只导出观测、共视和 PreparedEpoch 审计数据。
  try {
    if (!std::filesystem::exists(config_path)) {
      std::cerr << "Configuration file does not exist: " << config_path << "\n";
      return 1;
    }

    std::ifstream cfg_in(config_path);
    if (!cfg_in.is_open()) {
      std::cerr << "Failed to open configuration file: " << config_path << "\n";
      return 1;
    }

    nlohmann::json cfg_json;
    try {
      cfg_in >> cfg_json;
    } catch (const std::exception& e) {
      std::cerr << "Malformed JSON in configuration file: " << e.what() << "\n";
      return 1;
    }

    SolveConfig config = parse_solve_config(cfg_json, config_path.parent_path());

    if (config.input.rover.tcp) throw std::invalid_argument("prepare accepts files; use solve with preparation output for TCP");

    // 推导准备态输出路径
    PreparationOutputConfig prep_cfg = config.output.preparation;
    prep_cfg.enabled = true;
    if (prep_cfg.schema_version.empty()) {
      prep_cfg.schema_version = "1.0.0";
    }

    std::filesystem::path sol_path(config.output.solution_file);
    std::filesystem::path out_dir = sol_path.parent_path();
    if (out_dir.empty()) out_dir = ".";
    const std::string stem = sol_path.stem().string();

    if (!prep_cfg.base_observations_file.has_value() || prep_cfg.base_observations_file->empty()) {
      prep_cfg.base_observations_file = (out_dir / (stem + "-base-obs.jsonl")).string();
    }
    if (!prep_cfg.rover_observations_file.has_value() || prep_cfg.rover_observations_file->empty()) {
      prep_cfg.rover_observations_file = (out_dir / (stem + "-rover-obs.jsonl")).string();
    }
    if (!prep_cfg.prepared_epochs_file.has_value() || prep_cfg.prepared_epochs_file->empty()) {
      prep_cfg.prepared_epochs_file = (out_dir / (stem + "-prepared.jsonl")).string();
    }
    if (!prep_cfg.summary_file.has_value() || prep_cfg.summary_file->empty()) {
      prep_cfg.summary_file = (out_dir / (stem + "-summary.json")).string();
    }
    config.output.preparation = prep_cfg;

    // 在触碰任何输出文件前，严格校验输入与输出路径别名冲突（R07）
    validate_io_paths(config, config_path);

    // 0. 加载 BDS 轨道分类元数据
    navigation::OrbitCatalog catalog;
    if (config.input.bds_orbit_catalog.has_value()) {
      std::ifstream cat_file(*config.input.bds_orbit_catalog);
      if (!cat_file.is_open()) {
        std::cerr << "Failed to open explicit BDS orbit catalog: " << *config.input.bds_orbit_catalog << "\n";
        return 1;
      }
      try {
        catalog = navigation::OrbitCatalog::read(cat_file);
      } catch (const std::exception& e) {
        std::cerr << "Failed to parse BDS orbit catalog '" << *config.input.bds_orbit_catalog << "': " << e.what() << "\n";
        return 1;
      }
    } else {
      // R20: 仅检索相对配置文件所在目录及其 config 子目录，杜绝基于 cwd 的路径猜测与工作目录污染
      const std::vector<std::filesystem::path> candidate_catalogs = {
          config_path.parent_path() / "bds-orbits.txt",
          config_path.parent_path() / "config" / "bds-orbits.txt"
      };
      for (const auto& cat_path : candidate_catalogs) {
        if (!cat_path.empty() && std::filesystem::exists(cat_path)) {
          std::ifstream cat_file(cat_path);
          if (cat_file.is_open()) {
            try {
              catalog = navigation::OrbitCatalog::read(cat_file);
              break;
            } catch (const std::exception& e) {
              std::cerr << "Failed to parse orbit catalog '" << cat_path.string() << "': " << e.what() << "\n";
              return 1;
            }
          }
        }
      }
    }

    // 1. 初始化显式有界导航存储 (每星 4096 版本，最大 128 颗卫星) 并预加载导航
    navigation::NavigationStore store(4096, 128);
    try {
      load_navigation_files(config.input.navigation, store, catalog);
    } catch (const std::length_error& e) {
      std::cerr << "NavigationStore capacity exceeded: " << e.what() << "\n";
      return 1;
    } catch (const std::exception& e) {
      std::cerr << "Failed loading navigation files: " << e.what() << "\n";
      return 1;
    }

    // 若输入为 OEM 格式，在事后模式下预装其内嵌星历
    try {
      if (config.input.rover.format == InputFormat::NovatelOemBinary) {
        io::OemFileSource::preload_ephemerides(
            config.input.rover.path,
            decode::StationId{decode::StationRole::Rover, config.input.rover.station_id},
            store, catalog, config.input.oem_block_size);
      }
      if (config.input.base.has_value() && config.input.base->format == InputFormat::NovatelOemBinary) {
        io::OemFileSource::preload_ephemerides(
            config.input.base->path,
            decode::StationId{decode::StationRole::Base, config.input.base->station_id},
            store, catalog, config.input.oem_block_size);
      }
    } catch (const std::exception& e) {
      std::cerr << "Failed preloading OEM ephemerides: " << e.what() << "\n";
      return 1;
    }

    // 2. 打开输出写入器（执行防覆盖与暂存写入）
    io::PreparationWriter prep_writer(config.output.preparation);

    // 4. 构造统一测站观测源
    std::unique_ptr<io::IObservationSource> rover_source;
    try {
      if (config.input.rover.format == InputFormat::NovatelOemBinary) {
        rover_source = std::make_unique<io::OemFileSource>(
            config.input.rover.path,
            decode::StationId{decode::StationRole::Rover, config.input.rover.station_id},
            store, catalog, config.input.oem_block_size, config.input.rover.approximate_xyz_m);
      } else {
        rover_source = std::make_unique<io::RinexFileSource>(
            config.input.rover.path,
            decode::StationId{decode::StationRole::Rover, config.input.rover.station_id},
            config.input.rover.approximate_xyz_m);
      }
    } catch (const std::exception& e) {
      std::cerr << "Cannot open rover observation source: " << e.what() << "\n";
      return 1;
    }

    std::unique_ptr<io::IObservationSource> base_source;
    if (config.input.base.has_value() && !config.input.base->empty()) {
      try {
        if (config.input.base->format == InputFormat::NovatelOemBinary) {
          base_source = std::make_unique<io::OemFileSource>(
              config.input.base->path,
              decode::StationId{decode::StationRole::Base, config.input.base->station_id},
              store, catalog, config.input.oem_block_size, config.input.base->approximate_xyz_m);
        } else {
          base_source = std::make_unique<io::RinexFileSource>(
              config.input.base->path,
              decode::StationId{decode::StationRole::Base, config.input.base->station_id},
              config.input.base->approximate_xyz_m);
        }
      } catch (const std::exception& e) {
        std::cerr << "Cannot open base observation source: " << e.what() << "\n";
        return 1;
      }
    }

    // 5. 历元配对器与处理器
    sync::EpochPairer pairer(config);
    EpochProcessor processor(config, store);
    if (config.base_station.has_value() &&
        config.base_station->arp_ecef_m.allFinite() &&
        config.base_station->arp_ecef_m.norm() > 1000.0) {
      processor.set_base_seed(config.base_station->arp_ecef_m);
    } else if (base_source && base_source->approximate_xyz_m().has_value()) {
      processor.set_base_seed(*base_source->approximate_xyz_m());
    }

    if (config.input.rover.approximate_xyz_m.has_value()) {
      processor.set_rover_seed(*config.input.rover.approximate_xyz_m);
    } else if (rover_source->approximate_xyz_m().has_value()) {
      processor.set_rover_seed(*rover_source->approximate_xyz_m());
    } else if (config.base_station.has_value() &&
               config.base_station->arp_ecef_m.allFinite() &&
               config.base_station->arp_ecef_m.norm() > 1000.0) {
      processor.set_rover_seed(config.base_station->arp_ecef_m);
    }

    std::optional<core::GnssTime> t0;
    std::uint64_t last_arrival_ns = 0;

    auto compute_arrival_ns = [&](const core::GnssTime& t) -> std::uint64_t {
      if (!t0.has_value()) {
        t0 = t;
        return 0;
      }
      const double dt_s = core::seconds_between(t, *t0);
      if (dt_s < 0.0) return last_arrival_ns;
      return static_cast<std::uint64_t>(dt_s * 1e9);
    };

    std::size_t total_base_read = 0;
    std::size_t total_rover_read = 0;
    std::size_t paired_count = 0;
    std::size_t unpaired_count = 0;
    std::size_t unpaired_base_count = 0;
    std::size_t dual_spp_success = 0;
    std::map<std::string, std::size_t> common_dist;

    auto process_outcomes = [&](const std::vector<sync::PairOutcome>& outcomes) {
      for (const auto& outcome : outcomes) {
        if (std::holds_alternative<sync::EpochPair>(outcome)) {
          const auto& pair = std::get<sync::EpochPair>(outcome);
          ++paired_count;
          auto prepared = processor.prepare(pair);
          prep_writer.write_prepared_epoch(prepared, paired_count);
          if (prepared.status == PreparationStatus::Complete) {
            ++dual_spp_success;
          }
          const auto n_common = prepared.common_satellites.size();
          std::string bucket;
          if (n_common == 0) bucket = "0";
          else if (n_common <= 3) bucket = "1-3";
          else if (n_common <= 6) bucket = "4-6";
          else if (n_common <= 9) bucket = "7-9";
          else bucket = "10+";
          ++common_dist[bucket];
        } else if (std::holds_alternative<sync::Unpaired>(outcome)) {
          ++unpaired_count;
        } else if (std::holds_alternative<sync::UnpairedBase>(outcome)) {
          ++unpaired_base_count;
        }
      }
    };

    auto curr_rover = rover_source->next_epoch();
    if (curr_rover) {
      ++total_rover_read;
      prep_writer.write_rover_observation(*curr_rover);
    }
    auto curr_base = base_source ? base_source->next_epoch() : nullptr;
    if (curr_base) {
      ++total_base_read;
      prep_writer.write_base_observation(*curr_base);
    }

    while (curr_rover || curr_base) {
      if (curr_rover && curr_base) {
        const double dt = core::seconds_between(curr_rover->time, curr_base->time);
        if (std::abs(dt) < 1e-4) {
          const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_rover->time));
          last_arrival_ns = arr;
          process_outcomes(pairer.push(curr_base, arr));
          process_outcomes(pairer.push(curr_rover, arr));
          process_outcomes(pairer.advance(arr));
          curr_base = base_source->next_epoch();
          if (curr_base) {
            ++total_base_read;
            prep_writer.write_base_observation(*curr_base);
          }
          curr_rover = rover_source->next_epoch();
          if (curr_rover) {
            ++total_rover_read;
            prep_writer.write_rover_observation(*curr_rover);
          }
        } else if (dt < 0.0) {
          const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_rover->time));
          last_arrival_ns = arr;
          process_outcomes(pairer.push(curr_rover, arr));
          process_outcomes(pairer.advance(arr));
          curr_rover = rover_source->next_epoch();
          if (curr_rover) {
            ++total_rover_read;
            prep_writer.write_rover_observation(*curr_rover);
          }
        } else {
          const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_base->time));
          last_arrival_ns = arr;
          process_outcomes(pairer.push(curr_base, arr));
          process_outcomes(pairer.advance(arr));
          curr_base = base_source->next_epoch();
          if (curr_base) {
            ++total_base_read;
            prep_writer.write_base_observation(*curr_base);
          }
        }
      } else if (curr_rover) {
        const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_rover->time));
        last_arrival_ns = arr;
        process_outcomes(pairer.push(curr_rover, arr));
        process_outcomes(pairer.advance(arr));
        curr_rover = rover_source->next_epoch();
        if (curr_rover) {
          ++total_rover_read;
          prep_writer.write_rover_observation(*curr_rover);
        }
      } else {
        const std::uint64_t arr = std::max(last_arrival_ns, compute_arrival_ns(curr_base->time));
        last_arrival_ns = arr;
        process_outcomes(pairer.push(curr_base, arr));
        process_outcomes(pairer.advance(arr));
        curr_base = base_source->next_epoch();
        if (curr_base) {
          ++total_base_read;
          prep_writer.write_base_observation(*curr_base);
        }
      }
    }

    const std::uint64_t final_now_ns = last_arrival_ns + 10000000000ULL;
    process_outcomes(pairer.finish(final_now_ns));

    io::PreparationSummary summary;
    summary.status = "completed";
    summary.total_base_epochs_read = total_base_read;
    summary.total_rover_epochs_read = total_rover_read;
    summary.paired_epochs = paired_count;
    summary.unpaired_epochs = unpaired_count;
    summary.unpaired_base_epochs = unpaired_base_count;
    summary.dual_spp_success_count = dual_spp_success;
    summary.common_satellites_distribution = common_dist;
    summary.sync_stats = pairer.sync_statistics();
    summary.config_digest = config.config_digest;
    summary.rover_data_kind = std::string(to_string(config.input.rover.data_kind.value_or(DataKind::Unknown)));
    summary.base_data_kind = std::string(to_string(config.input.base.has_value() ? config.input.base->data_kind.value_or(DataKind::Unknown) : DataKind::Unknown));
    if (prep_cfg.base_observations_file) summary.output_files["base_observations"] = *prep_cfg.base_observations_file;
    if (prep_cfg.rover_observations_file) summary.output_files["rover_observations"] = *prep_cfg.rover_observations_file;
    if (prep_cfg.prepared_epochs_file) summary.output_files["prepared_epochs"] = *prep_cfg.prepared_epochs_file;
    if (prep_cfg.summary_file) summary.output_files["summary"] = *prep_cfg.summary_file;

    prep_writer.write_summary(summary);
    prep_writer.finalize();

    std::cout << nlohmann::json{
        {"status", "completed"},
        {"mode", "preparation"},
        {"total_base_epochs_read", total_base_read},
        {"total_rover_epochs_read", total_rover_read},
        {"paired_epochs", paired_count},
        {"unpaired_epochs", unpaired_count},
        {"unpaired_base_epochs", unpaired_base_count},
        {"dual_spp_success_count", dual_spp_success},
        {"common_satellites_distribution", common_dist},
        {"output_files", summary.output_files},
        {"config_digest", summary.config_digest},
        {"rover_data_kind", summary.rover_data_kind},
        {"base_data_kind", summary.base_data_kind}
    }.dump(2) << "\n";

    return 0;
  } catch (const std::exception& e) {
    std::cerr << "prepare_file failed: " << e.what() << "\n";
    return 1;
  }
}

}  // namespace rtk::engine
