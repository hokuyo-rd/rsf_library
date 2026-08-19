// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636).
//
// SPDX-License-Identifier: Apache-2.0
//
// Connection management, command handling and payload dispatch.
//
// The class can be driven two ways:
//   * spinOnce() from a loop owned by the application - the natural fit for a
//     ROS 2 node, a game loop, or a web server's event loop;
//   * start() / stop(), which run that loop on an internal thread.
//
// Callbacks are invoked from whichever thread calls spinOnce(). They must not
// block for long: the 1 kHz streams share that thread.

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rsf/decoder.hpp"
#include "rsf/frame_parser.hpp"
#include "rsf/protocol.hpp"
#include "rsf/tcp_socket.hpp"
#include "rsf/types.hpp"

namespace rsf {

enum class ConnectionState {
  kDisconnected,
  kConnecting,
  kConnected,
};

const char* toString(ConnectionState state);

enum class LogLevel {
  kDebug,
  kInfo,
  kWarn,
  kError,
};

const char* toString(LogLevel level);

struct ClientConfig {
  std::string host = kDefaultHost;
  std::uint16_t port = kDefaultPort;

  std::chrono::milliseconds connect_timeout{3000};
  std::chrono::milliseconds receive_timeout{500};

  // Reconnect automatically after a drop, retrying every `reconnect_interval`.
  bool auto_reconnect = true;
  std::chrono::milliseconds reconnect_interval{1000};

  // Commands sent right after the socket comes up. Streaming must be started
  // before position estimation: see the state diagram in section 3.4.
  bool start_streaming_on_connect = true;
  bool start_rsf_on_connect = true;

  // Send STOP_RSF and STOP_STREAMING before closing, leaving the sensor in the
  // connected state rather than mid-stream.
  bool stop_on_disconnect = true;

  // When no frame has been decoded this long after connecting, the startup
  // commands are re-sent using the next candidate frame layout. This recovers
  // from a firmware build whose header dialect differs from `parser.layout`,
  // which cannot be detected from the receive path alone because nothing is
  // streaming yet. Set to zero to disable probing.
  std::chrono::milliseconds layout_probe_interval{750};

  std::size_t receive_chunk_size = 64 * 1024;
  bool tcp_no_delay = true;
  int receive_buffer_size = 4 * 1024 * 1024;  // 0 leaves the OS default

  ParserOptions parser{};
};

// Every callback is optional; leaving one empty simply skips the decode work
// for that data type.
struct ClientCallbacks {
  // kUtmOdom, kLioOdom or kSwitchOdom - Odometry::source says which.
  std::function<void(const Odometry&)> on_odometry;
  std::function<void(const PointCloud&)> on_point_cloud;
  std::function<void(const Imu&)> on_imu;
  // kFix or kSwitchFix - NavSatFix::source says which.
  std::function<void(const NavSatFix&)> on_nav_sat_fix;
  std::function<void(const GgaSentence&)> on_gga;
  std::function<void(const RmcSentence&)> on_rmc;
  std::function<void(const ZdaSentence&)> on_zda;
  // kSwitchOdomState or kSwitchFixState.
  std::function<void(const TextStatus&, StabilityState)> on_stability;
  // kSwitchOdomType or kSwitchFixType.
  std::function<void(const TextStatus&, const SourceInfo&)> on_source;
  std::function<void(const Diagnostics&)> on_diagnostics;

  // Raw frame hook, called before decoding and for every message type. Useful
  // for recording a capture or relaying frames verbatim to a viewer backend.
  // The payload pointer is only valid for the duration of the call.
  std::function<void(const FrameView&)> on_frame;

  // ACK and WARN responses. `text` carries the payload of a WARN, if any.
  std::function<void(MessageType, const std::string&)> on_response;

  std::function<void(ConnectionState)> on_connection_state;
  std::function<void(LogLevel, const std::string&)> on_log;
};

struct ClientStats {
  std::uint64_t bytes_received = 0;
  std::uint64_t frames_received = 0;
  std::uint64_t decode_errors = 0;
  std::uint64_t crc_errors = 0;
  std::uint64_t resyncs = 0;
  std::uint64_t connect_attempts = 0;
  std::uint64_t disconnects = 0;
  std::uint64_t commands_sent = 0;
  // Frame counter per data type, indexed by the DataType value (1..15).
  std::uint64_t data_type_counts[kMaxDataType + 1] = {};
};

class Client {
 public:
  Client();
  explicit Client(const ClientConfig& config);
  Client(const ClientConfig& config, const ClientCallbacks& callbacks);
  ~Client();

  Client(const Client&) = delete;
  Client& operator=(const Client&) = delete;

  // Only safe before start(); afterwards the receive thread owns them.
  void setCallbacks(const ClientCallbacks& callbacks);
  const ClientConfig& config() const { return config_; }

  // Opens the socket and issues the configured startup commands. spinOnce()
  // calls this on its own when auto_reconnect is enabled.
  bool connect();
  void disconnect();
  bool isConnected() const { return state_.load() == ConnectionState::kConnected; }
  ConnectionState state() const { return state_.load(); }

  // Reads whatever is available and dispatches complete frames. Returns false
  // only when the client is disconnected and will not retry; a timeout with no
  // data is a normal true.
  bool spinOnce(std::chrono::milliseconds timeout);
  bool spinOnce() { return spinOnce(config_.receive_timeout); }

  // Runs spinOnce() on an internal thread until stop() is called.
  void start();
  void stop();
  bool isRunning() const { return running_.load(); }

  // Thread safe with respect to the receive thread.
  bool sendCommand(CommandType command);

  // Commands carry no payload in C-42-04636. This overload exists for the
  // vendor extensions that do, such as kSetIpAddress.
  bool sendCommand(CommandType command, const std::uint8_t* payload, std::size_t payload_size);

  ClientStats stats() const;
  // Resolved wire dialect, valid once the first frame has been decoded.
  bool layoutResolved() const { return parser_.layoutResolved(); }
  FrameLayout layout() const { return parser_.layout(); }

 private:
  void dispatch(const FrameView& frame);
  void dispatchData(const FrameView& frame);
  void handleOdometry(const FrameView& frame);
  void handleNavSatFix(const FrameView& frame);
  void handleTextStatus(const FrameView& frame);

  bool sendCommandWithLayout(CommandType command, const std::uint8_t* payload,
                             std::size_t payload_size, const FrameLayout& layout);
  bool sendStartupCommands(const FrameLayout& layout);
  const FrameLayout& startupLayout() const;
  void probeLayoutIfStalled();
  void setState(ConnectionState state);
  void log(LogLevel level, const std::string& message);
  void closeSocket(bool graceful);
  void run();

  ClientConfig config_;
  ClientCallbacks callbacks_;

  TcpSocket socket_;
  FrameParser parser_;
  std::vector<std::uint8_t> receive_buffer_;
  std::vector<std::uint8_t> send_buffer_;

  // Reused across frames so that the 20 Hz cloud does not reallocate.
  PointCloud cloud_;
  std::string text_;

  std::atomic<ConnectionState> state_{ConnectionState::kDisconnected};
  std::atomic<bool> running_{false};
  std::thread thread_;

  mutable std::mutex send_mutex_;
  std::uint32_t sequence_ = 0;

  mutable std::mutex stats_mutex_;
  ClientStats stats_;

  std::chrono::steady_clock::time_point next_connect_attempt_{};
  std::chrono::steady_clock::time_point last_frame_time_{};
  std::vector<FrameLayout> probe_layouts_;
  std::size_t probe_index_ = 0;
};

}  // namespace rsf
