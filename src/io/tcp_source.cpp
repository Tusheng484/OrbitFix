#include "rtk/io/tcp_source.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#endif

namespace rtk::io {

namespace {

#ifdef _WIN32
struct WinsockInit {
  WinsockInit() {
    WSADATA data;
    const int rc = WSAStartup(MAKEWORD(2, 2), &data);
    if (rc != 0) throw std::runtime_error("WSAStartup failed: " + std::to_string(rc));
  }
  ~WinsockInit() { WSACleanup(); }
};

bool ensure_winsock_initialized() noexcept {
  try {
    static WinsockInit init;
    (void)init;
    return true;
  } catch (...) {
    return false;
  }
}

using NativeSocket = SOCKET;
constexpr NativeSocket kInvalidSocket = INVALID_SOCKET;
void close_native_socket(NativeSocket socket) noexcept {
  if (socket != kInvalidSocket) {
    shutdown(socket, SD_BOTH);
    closesocket(socket);
  }
}
bool set_socket_nonblocking(NativeSocket socket) noexcept {
  u_long mode = 1;
  return ioctlsocket(socket, FIONBIO, &mode) == 0;
}
int get_last_net_error() noexcept { return WSAGetLastError(); }
bool is_interrupted_error(int error) noexcept { return error == WSAEINTR; }
bool is_would_block(int error) noexcept {
  return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS || error == WSAEALREADY;
}
#else
bool ensure_winsock_initialized() noexcept { return true; }
using NativeSocket = int;
constexpr NativeSocket kInvalidSocket = -1;
void close_native_socket(NativeSocket socket) noexcept {
  if (socket != kInvalidSocket) {
    shutdown(socket, SHUT_RDWR);
    close(socket);
  }
}
bool set_socket_nonblocking(NativeSocket socket) noexcept {
  const int flags = fcntl(socket, F_GETFL, 0);
  return flags >= 0 && fcntl(socket, F_SETFL, flags | O_NONBLOCK) == 0;
}
int get_last_net_error() noexcept { return errno; }
bool is_interrupted_error(int error) noexcept { return error == EINTR; }
bool is_would_block(int error) noexcept {
  return error == EWOULDBLOCK || error == EAGAIN || error == EINPROGRESS || error == EALREADY;
}
#endif

constexpr std::size_t kMaxReadChunk = 64 * 1024;
constexpr auto kCancelPollInterval = std::chrono::milliseconds(50);

enum class WaitResult { Ready, Timeout, Cancelled, Error };

WaitResult wait_socket(NativeSocket socket, bool for_write,
                       std::chrono::steady_clock::time_point deadline,
                       const std::atomic<bool>& interrupted) noexcept {
  for (;;) {
    if (interrupted.load(std::memory_order_relaxed)) return WaitResult::Cancelled;
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return WaitResult::Timeout;

#ifndef _WIN32
    if (socket < 0 || socket >= FD_SETSIZE) return WaitResult::Error;
#endif
    fd_set read_fds;
    fd_set write_fds;
    fd_set except_fds;
    FD_ZERO(&read_fds);
    FD_ZERO(&write_fds);
    FD_ZERO(&except_fds);
    if (for_write) FD_SET(socket, &write_fds);
    else FD_SET(socket, &read_fds);
    FD_SET(socket, &except_fds);

    const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
    const auto slice = std::min(remaining, std::chrono::duration_cast<std::chrono::microseconds>(kCancelPollInterval));
    timeval timeout{};
    timeout.tv_sec = static_cast<long>(slice.count() / 1'000'000);
    timeout.tv_usec = static_cast<long>(slice.count() % 1'000'000);
#ifdef _WIN32
    const int selected = select(0, for_write ? nullptr : &read_fds,
                                for_write ? &write_fds : nullptr, &except_fds, &timeout);
#else
    const int selected = select(socket + 1, for_write ? nullptr : &read_fds,
                                for_write ? &write_fds : nullptr, &except_fds, &timeout);
#endif
    if (selected > 0) return WaitResult::Ready;
    if (selected == 0) continue;
    if (is_interrupted_error(get_last_net_error())) continue;
    return WaitResult::Error;
  }
}

}  // namespace

bool is_numeric_tcp_host(const std::string& host) noexcept {
  if (host == "localhost") return true;
  if (host.empty() || !ensure_winsock_initialized()) return false;
  std::array<unsigned char, 16> address{};
  return inet_pton(AF_INET, host.c_str(), address.data()) == 1 ||
         inet_pton(AF_INET6, host.c_str(), address.data()) == 1;
}

struct TcpSource::Impl {
  NativeSocket socket_fd = kInvalidSocket;
  // Serializes connect/read/disconnect socket access; interrupt never waits on this lock.
  std::mutex socket_mutex;
};

TcpSource::TcpSource(TcpClientConfig config)
    : impl_(std::make_unique<Impl>()), config_(std::move(config)) {
  if (!ensure_winsock_initialized()) throw std::runtime_error("WSAStartup failed");
  if (!is_numeric_tcp_host(config_.host) || config_.port == 0 ||
      config_.connect_timeout_ms == 0 || config_.read_timeout_ms == 0 ||
      config_.idle_timeout_ms == 0 || config_.max_queue_bytes == 0 ||
      !std::isfinite(config_.retry_backoff_base_s) || config_.retry_backoff_base_s <= 0.0) {
    throw std::invalid_argument("invalid TCP source configuration");
  }
  if (config_.host == "localhost") config_.host = "127.0.0.1";
}

TcpSource::~TcpSource() { disconnect(); }

TcpSource::TcpSource(TcpSource&& other) noexcept
    : impl_(std::move(other.impl_)), config_(std::move(other.config_)),
      state_(other.state_.load()), generation_(other.generation_.load()),
      interrupted_(other.interrupted_.load()), overflowed_(other.overflowed_.load()) {
  std::lock_guard<std::mutex> lock(other.queue_mutex_);
  byte_queue_ = std::move(other.byte_queue_);
}

TcpSource& TcpSource::operator=(TcpSource&& other) noexcept {
  if (this != &other) {
    disconnect();
    impl_ = std::move(other.impl_);
    config_ = std::move(other.config_);
    state_.store(other.state_.load());
    generation_.store(other.generation_.load());
    interrupted_.store(other.interrupted_.load());
    overflowed_.store(other.overflowed_.load());
    std::lock_guard<std::mutex> lock(other.queue_mutex_);
    byte_queue_ = std::move(other.byte_queue_);
  }
  return *this;
}

bool TcpSource::connect() {
  if (!impl_) {
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return false;
  }
  std::lock_guard<std::mutex> socket_lock(impl_->socket_mutex);
  if (interrupted_.load(std::memory_order_relaxed)) {
    if (impl_->socket_fd != kInvalidSocket) {
      close_native_socket(impl_->socket_fd);
      impl_->socket_fd = kInvalidSocket;
    }
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return false;
  }
  if (impl_->socket_fd != kInvalidSocket) {
    close_native_socket(impl_->socket_fd);
    impl_->socket_fd = kInvalidSocket;
  }
  state_.store(TcpConnectionState::Connecting, std::memory_order_relaxed);

  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_protocol = IPPROTO_TCP;
  hints.ai_flags = AI_NUMERICHOST;
  const std::string port_string = std::to_string(config_.port);
  addrinfo* addresses = nullptr;
  if (getaddrinfo(config_.host.c_str(), port_string.c_str(), &hints, &addresses) != 0 || !addresses) {
    state_.store(TcpConnectionState::Disconnected, std::memory_order_relaxed);
    return false;
  }

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.connect_timeout_ms);
  NativeSocket connected_socket = kInvalidSocket;
  for (addrinfo* address = addresses; address && !interrupted_.load(std::memory_order_relaxed); address = address->ai_next) {
    NativeSocket candidate = socket(address->ai_family, address->ai_socktype, address->ai_protocol);
    if (candidate == kInvalidSocket) continue;
    if (!set_socket_nonblocking(candidate)) {
      close_native_socket(candidate);
      continue;
    }

    const int rc = ::connect(candidate, address->ai_addr, static_cast<int>(address->ai_addrlen));
    if (rc == 0) {
      connected_socket = candidate;
      break;
    }
    const int connect_error = get_last_net_error();
    if (is_would_block(connect_error) || is_interrupted_error(connect_error)) {
      const WaitResult wait = wait_socket(candidate, true, deadline, interrupted_);
      if (wait == WaitResult::Ready && !interrupted_.load(std::memory_order_relaxed)) {
        int socket_error = 0;
#ifdef _WIN32
        int option_length = sizeof(socket_error);
        const int option_rc = getsockopt(candidate, SOL_SOCKET, SO_ERROR,
                                         reinterpret_cast<char*>(&socket_error), &option_length);
#else
        socklen_t option_length = sizeof(socket_error);
        const int option_rc = getsockopt(candidate, SOL_SOCKET, SO_ERROR,
                                         &socket_error, &option_length);
#endif
        if (option_rc == 0 && socket_error == 0) connected_socket = candidate;
      }
    }
    if (connected_socket != candidate) close_native_socket(candidate);
    if (std::chrono::steady_clock::now() >= deadline) break;
  }
  freeaddrinfo(addresses);

  if (interrupted_.load(std::memory_order_relaxed)) {
    if (connected_socket != kInvalidSocket) close_native_socket(connected_socket);
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return false;
  }
  if (connected_socket == kInvalidSocket) {
    state_.store(TcpConnectionState::Disconnected, std::memory_order_relaxed);
    return false;
  }
  impl_->socket_fd = connected_socket;
  generation_.fetch_add(1, std::memory_order_relaxed);
  state_.store(TcpConnectionState::Connected, std::memory_order_relaxed);
  return true;
}

void TcpSource::disconnect() noexcept {
  if (!impl_) {
    state_.store(TcpConnectionState::Disconnected, std::memory_order_relaxed);
    return;
  }
  std::lock_guard<std::mutex> socket_lock(impl_->socket_mutex);
  if (impl_->socket_fd != kInvalidSocket) {
    close_native_socket(impl_->socket_fd);
    impl_->socket_fd = kInvalidSocket;
  }
  state_.store(interrupted_.load(std::memory_order_relaxed)
                   ? TcpConnectionState::Interrupted
                   : TcpConnectionState::Disconnected,
               std::memory_order_relaxed);
}

void TcpSource::interrupt() noexcept {
  interrupted_.store(true, std::memory_order_relaxed);
}

std::ptrdiff_t TcpSource::receive_into_queue(std::size_t chunk_size, std::optional<std::uint32_t> timeout_ms) {
  if (chunk_size == 0) throw std::invalid_argument("TCP receive chunk size must be positive");
  if (!impl_) return -1;
  std::lock_guard<std::mutex> socket_lock(impl_->socket_mutex);
  if (interrupted_.load(std::memory_order_relaxed)) {
    if (impl_->socket_fd != kInvalidSocket) {
      close_native_socket(impl_->socket_fd);
      impl_->socket_fd = kInvalidSocket;
    }
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return -1;
  }
  const NativeSocket socket_fd = impl_->socket_fd;
  if (state_.load(std::memory_order_relaxed) != TcpConnectionState::Connected || socket_fd == kInvalidSocket) return -1;

  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(std::min(config_.read_timeout_ms, timeout_ms.value_or(config_.read_timeout_ms)));
  const WaitResult wait = wait_socket(socket_fd, false, deadline, interrupted_);
  if (wait == WaitResult::Cancelled) {
    if (impl_->socket_fd == socket_fd) {
      close_native_socket(socket_fd);
      impl_->socket_fd = kInvalidSocket;
    }
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return -1;
  }
  if (wait == WaitResult::Timeout) return 0;
  if (wait == WaitResult::Error) {
    close_native_socket(socket_fd);
    impl_->socket_fd = kInvalidSocket;
    state_.store(TcpConnectionState::Disconnected, std::memory_order_relaxed);
    return -1;
  }
  if (interrupted_.load(std::memory_order_relaxed)) {
    close_native_socket(socket_fd);
    impl_->socket_fd = kInvalidSocket;
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return -1;
  }

  const std::size_t bounded_chunk = std::min({chunk_size, kMaxReadChunk,
      static_cast<std::size_t>(std::numeric_limits<int>::max())});
  std::array<std::uint8_t, kMaxReadChunk> buffer{};
#ifdef _WIN32
  const int count = recv(socket_fd, reinterpret_cast<char*>(buffer.data()),
                         static_cast<int>(bounded_chunk), 0);
#else
  const ssize_t count = recv(socket_fd, buffer.data(), bounded_chunk, 0);
#endif
  if (count == 0) {
    close_native_socket(socket_fd);
    impl_->socket_fd = kInvalidSocket;
    state_.store(TcpConnectionState::Disconnected, std::memory_order_relaxed);
    return -1;
  }
  if (count < 0) {
    const int error = get_last_net_error();
    if (is_would_block(error) || is_interrupted_error(error)) return 0;
    close_native_socket(socket_fd);
    impl_->socket_fd = kInvalidSocket;
    state_.store(TcpConnectionState::Disconnected, std::memory_order_relaxed);
    return -1;
  }
  if (interrupted_.load(std::memory_order_relaxed)) {
    close_native_socket(socket_fd);
    impl_->socket_fd = kInvalidSocket;
    state_.store(TcpConnectionState::Interrupted, std::memory_order_relaxed);
    return -1;
  }

  const auto bytes_read = static_cast<std::size_t>(count);
  {
    std::lock_guard<std::mutex> queue_lock(queue_mutex_);
    if (bytes_read > config_.max_queue_bytes) {
      overflowed_.store(true, std::memory_order_relaxed);
      byte_queue_.clear();
      const auto first = buffer.begin() + static_cast<std::ptrdiff_t>(bytes_read - config_.max_queue_bytes);
      byte_queue_.insert(byte_queue_.end(), first, buffer.begin() + count);
    } else {
      const std::size_t available_before_insert = config_.max_queue_bytes - bytes_read;
      if (byte_queue_.size() > available_before_insert) {
        overflowed_.store(true, std::memory_order_relaxed);
        const std::size_t discard = byte_queue_.size() - available_before_insert;
        byte_queue_.erase(byte_queue_.begin(), byte_queue_.begin() + static_cast<std::ptrdiff_t>(discard));
      }
      byte_queue_.insert(byte_queue_.end(), buffer.begin(), buffer.begin() + count);
    }
  }
  return static_cast<std::ptrdiff_t>(bytes_read);
}

std::vector<std::uint8_t> TcpSource::pop_bytes(std::size_t max_bytes) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  const std::size_t count = std::min(max_bytes, byte_queue_.size());
  if (count == 0) return {};
  std::vector<std::uint8_t> result(byte_queue_.begin(), byte_queue_.begin() + static_cast<std::ptrdiff_t>(count));
  byte_queue_.erase(byte_queue_.begin(), byte_queue_.begin() + static_cast<std::ptrdiff_t>(count));
  return result;
}

std::size_t TcpSource::queue_size() const {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  return byte_queue_.size();
}

}  // namespace rtk::io
