#pragma once
#include "rtk/engine/solve_config.hpp"
#include "rtk/navigation/store.hpp"
#include "rtk/navigation/orbit_catalog.hpp"
#include <functional>
#include <memory>

namespace rtk::engine {
struct TcpStreamCallbacks {
  std::function<void(std::shared_ptr<const decode::MeasurementEpoch>, std::uint64_t)> epoch;
  std::function<void(std::uint64_t)> tick;
  std::function<void(std::uint64_t)> reset;
  std::function<void(const nlohmann::json&)> transport;
  std::function<bool()> stop_requested;
};
/// Workers own sockets only; decoder/navigation/solver callbacks run on the caller thread.
nlohmann::json run_tcp_stream(const SolveConfig& config, navigation::NavigationStore& store,
                             const navigation::OrbitCatalog& catalog, const TcpStreamCallbacks& callbacks);
}
