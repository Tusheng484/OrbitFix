#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rtk::io {

enum class TcpConnectionState {
  Disconnected,
  Connecting,
  Connected,
  Interrupted,
  Closed
};

inline std::string_view to_string(TcpConnectionState state) noexcept {
  switch (state) {
    case TcpConnectionState::Disconnected: return "disconnected";
    case TcpConnectionState::Connecting: return "connecting";
    case TcpConnectionState::Connected: return "connected";
    case TcpConnectionState::Interrupted: return "interrupted";
    case TcpConnectionState::Closed: return "closed";
  }
  return "unknown";
}

/// TCP 数据源参数；超出 max_queue_bytes 时丢弃旧字节并置 overflowed。
struct TcpClientConfig {
  std::string host = "127.0.0.1";
  std::uint16_t port = 0;
  std::uint32_t connect_timeout_ms = 5000;
  std::uint32_t read_timeout_ms = 100;
  std::uint32_t idle_timeout_ms = 15000;
  std::uint32_t max_retries = 10;
  double retry_backoff_base_s = 1.0;
  std::size_t max_queue_bytes = 8 * 1024 * 1024;  // 8 MiB 队列控制阈值，边界见结构说明。
};

/// 只接受数字 IPv4/IPv6 地址及 localhost；不会进行网络或 DNS 查询。
bool is_numeric_tcp_host(const std::string& host) noexcept;

class TcpSource {
 public:
  /// 创建未连接的数据源；构造不发起网络访问。
  explicit TcpSource(TcpClientConfig config);
  ~TcpSource();

  TcpSource(const TcpSource&) = delete;
  TcpSource& operator=(const TcpSource&) = delete;
  TcpSource(TcpSource&&) noexcept;
  TcpSource& operator=(TcpSource&&) noexcept;

  // 发起连接（支持超时设置）；成功后 generation 加一，用于隔离重连前后的字节流。
  bool connect();

  // 安全关闭并断开连接；已排队字节保留，调用方可按需清理。
  void disconnect() noexcept;

  // 打断当前连接或阻塞读取；receive_into_queue 返回负数。
  void interrupt() noexcept;

  // 从网络套接字读取一块数据存入内部有界队列。单次最多读取 64 KiB。
  // 返回本次读取字节数，0 表示读取超时无数据，负数表示连接断开或错误。
  std::ptrdiff_t receive_into_queue(std::size_t chunk_size = 4096,
                                  std::optional<std::uint32_t> timeout_ms = std::nullopt);

  // 从有界队列按 FIFO 提取最多 max_bytes 字节数据。
  std::vector<std::uint8_t> pop_bytes(std::size_t max_bytes);

  // 状态与诊断查询；generation 每次成功建立连接递增。
  TcpConnectionState state() const noexcept { return state_.load(std::memory_order_relaxed); }
  std::uint64_t generation() const noexcept { return generation_.load(std::memory_order_relaxed); }
  bool is_overflowed() const noexcept { return overflowed_.load(std::memory_order_relaxed); }
  std::size_t queue_size() const;
  void clear_overflow() noexcept { overflowed_.store(false, std::memory_order_relaxed); }

  const TcpClientConfig& config() const noexcept { return config_; }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;

  TcpClientConfig config_;
  std::atomic<TcpConnectionState> state_{TcpConnectionState::Disconnected};
  std::atomic<std::uint64_t> generation_{0};
  std::atomic<bool> interrupted_{false};
  std::atomic<bool> overflowed_{false};

  mutable std::mutex queue_mutex_;
  std::deque<std::uint8_t> byte_queue_;
};

}  // namespace rtk::io
