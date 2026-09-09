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

// Which clock fills the `stamp` field of the decoded payloads.
//
// The sensor stamps every frame with its own clock, and that clock is only as
// good as whatever disciplines it - on a unit with no GNSS fix it can sit a
// long way from the host. Measured on an RSF-X001 with no fix, its stamps ran
// about 0.7 s behind the PC, which is far outside what a navigation stack
// tolerates.
enum class StampSource {
  // The sensor's own clock, as carried in the frame header. Correct as long as
  // the sensor clock is synchronised with the host.
  kSensor,

  // The host clock: the sensor's timestamps moved onto it by one shared,
  // continuously measured offset.
  //
  // The offset is applied to every stream alike, which is the part that matters.
  // Stamping each message with its own arrival time instead looks equivalent and
  // is not: the sensor stamps a cloud at acquisition, before the odometry it
  // goes on to produce, whereas arrival time puts the cloud after that odometry.
  // Measured here, doing it per message moved the point cloud from 22 ms behind
  // the newest transform to 27 ms ahead, and tf2 lookups went from 6 % failing
  // to 99 %. Shifting everything by one offset keeps the absolute values on the
  // host clock while leaving the timing between streams exactly as the sensor
  // reported it.
  kReceive,
};

const char* toString(StampSource source);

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
  // connected state rather than mid-stream. Only what was actually started is
  // stopped, whether it was started by `start_*_on_connect` or by a later
  // sendCommand(), so a caller that drives the state machine itself still gets
  // a clean shutdown.
  bool stop_on_disconnect = true;

  // When no frame has been decoded this long after connecting, the startup
  // commands are re-sent using the next candidate frame layout. This recovers
  // from a firmware build whose header dialect differs from `parser.layout`,
  // which cannot be detected from the receive path alone because nothing is
  // streaming yet. Set to zero to disable probing.
  std::chrono::milliseconds layout_probe_interval{750};

  // Clock used for the `stamp` field of every decoded payload. `sensor_stamp`
  // carries the wire value either way, so nothing is lost by changing this.
  StampSource stamp_source = StampSource::kSensor;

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

  // Current estimate of how far the sensor clock sits from this host's, in
  // nanoseconds, positive when the sensor is behind. Zero until the first frame
  // arrives. Worth watching: on a unit with no time reference this drifts.
  std::int64_t clockOffsetNanoseconds() const { return clock_offset_ns_; }

  // False until enough samples have been seen to settle the offset. While it is
  // false the payload stamps carry the sensor's own clock, so a consumer that
  // needs them on the host clock should wait for this.
  bool clockOffsetReady() const { return clock_offset_valid_; }
  // Resolved wire dialect, valid once the first frame has been decoded.
  bool layoutResolved() const { return parser_.layoutResolved(); }
  FrameLayout layout() const { return parser_.layout(); }

 private:
  // The stamp to hand to the callbacks for this frame, per config_.stamp_source.
  // Updates the clock offset estimate as a side effect, so it is not const.
  Timestamp stampFor(const FrameView& frame);
  void updateClockOffset(const Timestamp& sensor_stamp);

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

  // Host clock read when the current batch of bytes came off the socket.
  Timestamp receive_stamp_;

  // Sensor-to-host clock offset in nanoseconds, tracked as the smallest
  // (arrival - sensor stamp) seen in a window: transport latency is always
  // positive, so the smallest sample sits closest to the true offset.
  std::int64_t clock_offset_ns_ = 0;
  bool clock_offset_valid_ = false;
  std::int64_t offset_window_min_ = 0;
  Timestamp offset_window_start_;

  static constexpr std::int64_t kOffsetWindowNs = 1000000000;  // re-estimate every second
  // Beyond this, treat the change as a clock step on one side and follow it at
  // once instead of easing toward it.
  static constexpr std::int64_t kOffsetJumpNs = 100000000;  // 100 ms
  // Otherwise the offset eases, so that published stamps stay monotonic.
  static constexpr std::int64_t kOffsetSlewNs = 2000000;  // 2 ms per window
  // Samples are collected for this long before an offset is adopted, so that it
  // starts from a minimum rather than from one inflated first reading.
  static constexpr std::int64_t kOffsetWarmupNs = 500000000;  // 500 ms
  Timestamp warmup_start_;

  std::chrono::steady_clock::time_point next_connect_attempt_{};
  std::chrono::steady_clock::time_point last_frame_time_{};
  std::vector<FrameLayout> probe_layouts_;
  std::size_t probe_index_ = 0;

  // What has been started on this connection, so that stop_on_disconnect stops
  // exactly that. Tracking the commands actually sent, rather than reading the
  // start_*_on_connect settings, is what lets a caller send START_RSF itself
  // and still have STOP_RSF go out on the way down. rsf_node2 does exactly
  // that: it has to see whether position estimation is already running before
  // it decides to start it.
  // Atomic because a command may be sent from any thread - rsf_node2 sends
  // START_RSF from its executor - while closeSocket() reads them on whichever
  // thread is tearing the connection down.
  std::atomic<bool> streaming_started_{false};
  std::atomic<bool> rsf_started_{false};
};

}  // namespace rsf
