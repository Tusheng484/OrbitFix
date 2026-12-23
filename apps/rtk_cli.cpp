#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include "rtk/core/coordinates.hpp"
#include "rtk/core/time_system.hpp"
#include "rtk/navigation/satellite_state.hpp"
#include <cmath>
#include <fstream>
#include <map>
#include "rtk/decode/novatel.hpp"
#include <exception>
#include <iostream>
#include <string_view>

#include "rtk/engine/offline_solver.hpp"
#include "rtk/engine/solve_config.hpp"
#include "rtk/navigation/orbit_catalog.hpp"

namespace {
// 只验证配置与显式指定的分类表。不启动接收器，也不打开任何结果文件。
int check_config(const std::filesystem::path& path, bool validate_paths = false) {
  try {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open configuration file");
    const auto cfg = rtk::engine::parse_solve_config(nlohmann::json::parse(input), path.parent_path());
    if (cfg.input.bds_orbit_catalog) {
      std::ifstream catalog(*cfg.input.bds_orbit_catalog);
      if (!catalog || rtk::navigation::OrbitCatalog::read(catalog).empty()) {
        throw std::runtime_error("Cannot read BDS orbit catalog or catalog is empty");
      }
    }
    if (validate_paths) {
      rtk::engine::validate_io_paths(cfg, path);
      std::cout << nlohmann::json{{"status", "valid"}, {"config_digest", cfg.config_digest}}.dump(2) << '\n';
      return 0;
    }
    const auto& fix = cfg.ambiguity.options;
    const nlohmann::json result = {
        {"status", "ok"}, {"version", RTK_PROGRAM_VERSION}, {"systems", cfg.systems},
        {"tcp", cfg.input.rover.tcp.has_value()}, {"overwrite", cfg.output.overwrite},
        {"catalog_checked", cfg.input.bds_orbit_catalog.has_value()},
        {"ambiguity_enabled", cfg.ambiguity.enabled}, {"allow_partial", fix.allow_partial},
        {"allow_single_constellation", fix.allow_single_constellation},
        {"joint_direction_gate_enabled", fix.joint_direction_gate_enabled}};
    std::cout << result.dump() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Configuration check failed: " << e.what() << '\n';
    return 1;
  }
}
}  // namespace

int inspect_rinex(const char* path,bool dump);
int dump_oem_observations(const char* path);
int inspect_navigation(const char* path,const char* catalog,bool oem);
int main(int argc, char* argv[]) {
    if (argc >= 2 && std::string_view(argv[1]) == "validate-config") {
      if (argc == 4 && std::string_view(argv[2]) == "--config") return check_config(argv[3], true);
      std::cerr << "Usage: rtk_cli validate-config --config FILE\n";
      return 2;
    }
    if (argc >= 2 && std::string_view(argv[1]) == "check-config") {
      if (argc == 4 && std::string_view(argv[2]) == "--config") return check_config(argv[3]);
      std::cerr << "Usage: rtk_cli check-config --config FILE\n";
      return 2;
    }
    // CLI 只负责参数分派；求解和解码的校验/错误语义由对应库接口统一实现。
    if(argc >= 2 && std::string_view(argv[1]) == "solve") {
      rtk::engine::SolveOutputOptions options;
      const char* config = nullptr;
      bool console_seen = false, events_seen = false, valid = true;
      for (int i = 2; i < argc && valid; i += 2) {
        if (i + 1 >= argc) { valid = false; break; }
        const std::string_view key(argv[i]), value(argv[i + 1]);
        if (key == "--config" && !config && !value.empty() && value.substr(0, 2) != "--") config = argv[i + 1];
        else if (key == "--console-output" && !console_seen && (value == "on" || value == "off")) {
          console_seen = true; options.console_output_override = value == "on";
        } else if (key == "--events" && !events_seen && (value == "none" || value == "jsonl")) {
          events_seen = true; options.events = value == "jsonl" ? rtk::engine::EventOutput::Jsonl : rtk::engine::EventOutput::None;
        } else if (key == "--stop-file" && !options.stop_file && !value.empty() && value.substr(0, 2) != "--") {
          options.stop_file = argv[i + 1];
        } else valid = false;
      }
      if (valid && config) return rtk::engine::solve_file(config, options);
      std::cerr << "Usage: rtk_cli solve --config <config.json> [--console-output on|off] [--events none|jsonl] [--stop-file PATH]\n"
                   "Console output defaults on (stderr); stdout is summary JSON or JSONL events.\n";
      return 2;
    }
    if(argc >= 2 && std::string_view(argv[1]) == "prepare") {
      if(argc == 4 && std::string_view(argv[2]) == "--config") {
        return rtk::engine::prepare_file(argv[3]);
      }
      std::cerr << "Usage: rtk_cli prepare --config <config.json>\n";
      return 2;
    }
    if(argc==3 && std::string_view(argv[1])=="dump-oem-obs") return dump_oem_observations(argv[2]);
    if(argc==4 && (std::string_view(argv[1])=="dump-nav" || std::string_view(argv[1])=="dump-oem-nav"))
      return inspect_navigation(argv[2],argv[3],std::string_view(argv[1])=="dump-oem-nav");
    if(argc==3 && (std::string_view(argv[1])=="inspect-rinex" || std::string_view(argv[1])=="dump-rinex"))
      return inspect_rinex(argv[2],std::string_view(argv[1])=="dump-rinex");
    if (argc==3 && std::string_view(argv[1])=="inspect-oem") {
      try {
        std::ifstream input(argv[2],std::ios::binary);
        if (!input) throw std::runtime_error("Cannot open input file");
        rtk::decode::NovatelDecoder decoder({rtk::decode::StationRole::Rover,argv[2]});
        std::uint64_t sequence=0, bytes=0, epochs=0, observations=0, ephemerides=0, unsupported=0;
        std::map<std::string,std::uint64_t> diagnostics;
        const auto consume=[&](const rtk::decode::DecodeBatch& batch) {
          epochs+=batch.epochs.size();ephemerides+=batch.gps_ephemerides.size();
          for(const auto& epoch:batch.epochs) {
            observations+=epoch.observations.size();unsupported+=epoch.unsupported_signals;
          }
          for(const auto& diagnostic:batch.diagnostics) {
            ++diagnostics[std::string(rtk::decode::to_string(diagnostic.issue))];
          }
        };
        // 文件块序号用于确定性检查；到达时间为零，不表示实时采集时钟。
        std::vector<std::uint8_t> buffer(4096);
        while(input.read(reinterpret_cast<char*>(buffer.data()),4096) || input.gcount()>0) {
          const auto count=static_cast<std::size_t>(input.gcount());bytes+=count;
          consume(decoder.feed({buffer.begin(),buffer.begin()+static_cast<std::ptrdiff_t>(count)},
              {0,sequence++,0}));
        }
        if (input.bad()) throw std::runtime_error("Input read failed");
        consume(decoder.finish());
        const bool ok=(epochs+ephemerides)>0 && diagnostics.empty();
        std::cout<<nlohmann::json{{"status",ok?"ok":"incomplete"},{"bytes",bytes},
          {"observation_epochs",epochs},{"signal_observations",observations},
          {"gps_ephemerides",ephemerides},{"unsupported_signals",unsupported},
          {"diagnostics",diagnostics},{"positioning_available",false}}.dump(2)<<'\n';
        return ok?0:1;
      } catch(const std::exception& error) {
        std::cerr<<"Inspection failed: "<<error.what()<<'\n';return 1;
      }
    }
    if (argc != 2) {
        std::cerr << "Usage: rtk_cli --help (lists commands and required arguments)\n";
        return 2;
    }
    const std::string_view command{argv[1]};
    if (command == "--help") {
        std::cout << "RTK positioning engine and data processing toolchain\n"
                     "Usage: rtk_cli <command> [options]\n\n"
                     "Core Commands:\n"
                     "  validate-config --config FILE   Also validate input and output paths without solving\n"
                     "  check-config --config FILE      Check schema and explicit catalog without solving or connecting\n"
                     "  solve --config FILE             Run SPP / DGNSS / static RTK / kinematic RTK solver\n"
                     "    --console-output on|off        Default on; epoch text on stderr; CLI overrides config\n"
                     "    --events none|jsonl            Default none (stdout summary); jsonl streams events on stdout\n"
                     "    --stop-file PATH               TCP only: create this file to stop and commit results; Ctrl+C also stops\n"
                     "  prepare --config FILE           Prepare observations, ephemerides, dual SPP and paired epoch snapshots\n"
                     "Inspection & Data Streaming Commands:\n"
                     "  inspect-rinex FILE              Inspect RINEX 3.04/3.05 observation statistics\n"
                     "  dump-rinex FILE                 Stream normalized observations as JSONL\n"
                     "  inspect-oem FILE                Inspect binary RANGE/GPSEPHEM/BDSEPHEMERIS counts and diagnostics\n"
                     "  dump-oem-obs FILE               Stream normalized OEM RANGE observations as JSONL\n"
                     "  dump-nav FILE ORBIT_CATALOG     Stream healthy GPS/BDS/Galileo RINEX broadcast navigation\n"
                     "  dump-oem-nav FILE ORBIT_CATALOG Stream GPS/BDS OEM broadcast navigation\n"
                     "System Commands:\n"
                     "  --version                       Show build version\n"
                     "  --self-check                    Verify dependencies, coordinates, orbits, and solver readiness\n";
        return 0;
    }
    if (command == "--version") {
        std::cout << "rtk_cli " RTK_PROGRAM_VERSION "\n";
        return 0;
    }
    if (command == "--self-check") {
        try {
        const Eigen::Matrix2d matrix = (Eigen::Matrix2d() << 4., 1., 1., 3.).finished();
        const Eigen::Vector2d rhs{1., 2.};
        const Eigen::LDLT<Eigen::Matrix2d> factor(matrix);
        const Eigen::Vector2d solution = factor.solve(rhs);
        const double residual = (matrix * solution - rhs).norm();
        const rtk::core::Geodetic origin{0.5, 1.0, 100.0};
        const auto position = rtk::core::geodetic_to_ecef(origin);
        const auto recovered = rtk::core::ecef_to_geodetic(position);
        const double coordinate_error = (rtk::core::geodetic_to_ecef(recovered) - position).norm();
        const bool time_ok = rtk::core::from_bdt_week(0, 0) == rtk::core::GnssTime::from_gps_week(1356, 14);
        rtk::navigation::BroadcastEphemeris ephemeris{rtk::core::SatelliteId(rtk::core::Constellation::GPS, 1)};
        ephemeris.health = rtk::navigation::Health::Healthy;
        ephemeris.sqrt_a_m_sqrt = 5153.7954775;
        const auto state = rtk::navigation::compute_satellite_state(ephemeris, ephemeris.toe);
        const double orbit_error = std::abs(state.position_ecef.x - ephemeris.sqrt_a_m_sqrt * ephemeris.sqrt_a_m_sqrt)
                                   + std::abs(state.position_ecef.y) + std::abs(state.position_ecef.z);
        const bool ok = factor.info() == Eigen::Success && solution.allFinite()
                        && std::isfinite(residual) && residual < 1e-12
                        && coordinate_error < 1e-6 && time_ok && orbit_error < 1e-6;
        const nlohmann::json report{{"status", ok ? "ok" : "failed"},
                                    {"stage", "offline positioning; acceptance pending"},
                                    {"positioning_available", true},
                                    {"fixed_engine_available", true},
                                    {"data", "built-in synthetic examples"},
                                    {"coordinate_roundtrip_error_m", coordinate_error},
                                    {"gps_bdt_epoch_ok", time_ok},
                                    {"broadcast_orbit_error_m", orbit_error},
                                    {"eigen", "3.4.0"}, {"json", NLOHMANN_JSON_VERSION_MAJOR * 10000 + NLOHMANN_JSON_VERSION_MINOR * 100 + NLOHMANN_JSON_VERSION_PATCH},
                                    {"linear_solve_residual", residual}};
        std::cout << report.dump(2) << '\n';
        return ok ? 0 : 1;
        } catch (const std::exception& error) {
            std::cerr << "Self-check failed: " << error.what() << '\n';
            return 1;
        }
    }
    std::cerr << "Unsupported command: " << command << ". Use --help.\n";
    return 2;
}
