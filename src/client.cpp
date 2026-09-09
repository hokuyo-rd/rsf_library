// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/client.hpp"

#include <algorithm>

namespace rsf {

const char* toString(ConnectionState state) {
  switch (state) {
    case ConnectionState::kDisconnected:
      return "disconnected";
    case ConnectionState::kConnecting:
      return "connecting";
    case ConnectionState::kConnected:
      return "connected";
  }
  return "unknown";
}

const char* toString(StampSource source) {
  switch (source) {
    case StampSource::kSensor:
      return "sensor";
    case StampSource::kReceive:
      return "receive";
  }
  return "unknown";
}

const char* toString(LogLevel level) {
  switch (level) {
    case LogLevel::kDebug:
      return "DEBUG";
    case LogLevel::kInfo:
      return "INFO";
    case LogLevel::kWarn:
      return "WARN";
    case LogLevel::kError:
      return "ERROR";
  }
  return "?";
}

Client::Client() : Client(ClientConfig{}, ClientCallbacks{}) {}

Client::Client(const ClientConfig& config) : Client(config, ClientCallbacks{}) {}

Client::Client(const ClientConfig& config, const ClientCallbacks& callbacks)
    : config_(config),
      callbacks_(callbacks),
      parser_(config.parser),
      probe_layouts_(candidateLayouts(config.parser.layout)) {
  receive_buffer_.resize(config_.receive_chunk_size > 0 ? config_.receive_chunk_size : 64 * 1024);
}

Client::~Client() {
  stop();
  disconnect();
}

void Client::setCallbacks(const ClientCallbacks& callbacks) {
  callbacks_ = callbacks;
}

// ******************** Connection ********************

void Client::setState(ConnectionState state) {
  const ConnectionState previous = state_.exchange(state);
  if (previous != state && callbacks_.on_connection_state) {
    callbacks_.on_connection_state(state);
  }
}

void Client::log(LogLevel level, const std::string& message) {
  if (callbacks_.on_log) {
    callbacks_.on_log(level, message);
  }
}

bool Client::connect() {
  disconnect();

  setState(ConnectionState::kConnecting);
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.connect_attempts;
  }

  log(LogLevel::kInfo, "connecting to " + config_.host + ":" + std::to_string(config_.port));

  if (!socket_.connect(config_.host, config_.port, config_.connect_timeout)) {
    log(LogLevel::kError, socket_.lastError());
    setState(ConnectionState::kDisconnected);
    return false;
  }

  if (config_.tcp_no_delay) {
    socket_.setNoDelay(true);
  }
  if (config_.receive_buffer_size > 0) {
    socket_.setReceiveBufferSize(config_.receive_buffer_size);
  }

  // The peer may be a different firmware build than the last one, so the
  // detected layout must not carry over. `probe_index_` is deliberately kept:
  // it remembers which dialect the startup commands last went out in, so a
  // reconnect to the same sensor does not have to rediscover it.
  parser_.reset();
  last_frame_time_ = std::chrono::steady_clock::now();
  // Nothing has been started over this socket yet, whatever the previous one
  // left behind.
  streaming_started_.store(false);
  rsf_started_.store(false);

  setState(ConnectionState::kConnected);
  log(LogLevel::kInfo, "connected to " + socket_.peer());

  if (!sendStartupCommands(startupLayout())) {
    log(LogLevel::kError, "failed to send the startup commands");
    closeSocket(false);
    return false;
  }

  return true;
}

void Client::closeSocket(bool graceful) {
  if (!socket_.isOpen()) {
    setState(ConnectionState::kDisconnected);
    return;
  }

  if (graceful && config_.stop_on_disconnect) {
    if (rsf_started_.load()) {
      sendCommand(CommandType::kStopRsf);
    }
    if (streaming_started_.load()) {
      sendCommand(CommandType::kStopStreaming);
    }
  }

  socket_.shutdown();
  socket_.close();
  setState(ConnectionState::kDisconnected);
}

void Client::disconnect() {
  const bool was_connected = socket_.isOpen();
  closeSocket(true);
  if (was_connected) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.disconnects;
  }
}

// ******************** Commands ********************

bool Client::sendCommandWithLayout(CommandType command, const std::uint8_t* payload,
                                   std::size_t payload_size, const FrameLayout& layout) {
  IoStatus status = IoStatus::kError;
  std::string error;

  // The send lock is released before logging, so that a log callback which
  // itself sends a command cannot deadlock.
  {
    std::lock_guard<std::mutex> lock(send_mutex_);
    if (!socket_.isOpen()) {
      return false;
    }

    encodeFrame(MessageType::kCmd, static_cast<std::uint8_t>(command), Timestamp::now(),
                sequence_++, payload, payload_size, layout, send_buffer_);
    status = socket_.sendAll(send_buffer_.data(), send_buffer_.size());
    if (status != IoStatus::kOk) {
      error = socket_.lastError();
    }
  }

  if (status != IoStatus::kOk) {
    log(LogLevel::kError, std::string("failed to send ") + toString(command) + ": " + error);
    return false;
  }

  {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    ++stats_.commands_sent;
  }

  // Remember what is running, so stop_on_disconnect stops exactly that. Tracked
  // from the commands that actually went out rather than from the
  // start_*_on_connect settings, so a caller driving the state machine itself
  // still gets a clean shutdown. RESET_RSF leaves estimation running, being
  // STOP_RSF and START_RSF back to back.
  switch (command) {
    case CommandType::kStartStreaming: streaming_started_.store(true); break;
    case CommandType::kStopStreaming:  streaming_started_.store(false); break;
    case CommandType::kStartRsf:
    case CommandType::kResetRsf:       rsf_started_.store(true); break;
    case CommandType::kStopRsf:        rsf_started_.store(false); break;
    default: break;
  }

  log(LogLevel::kDebug, std::string("sent ") + toString(command));
  return true;
}

bool Client::sendCommand(CommandType command) {
  return sendCommandWithLayout(command, nullptr, 0, parser_.layout());
}

bool Client::sendCommand(CommandType command, const std::uint8_t* payload,
                         std::size_t payload_size) {
  return sendCommandWithLayout(command, payload, payload_size, parser_.layout());
}

bool Client::sendStartupCommands(const FrameLayout& layout) {
  if (config_.start_streaming_on_connect) {
    if (!sendCommandWithLayout(CommandType::kStartStreaming, nullptr, 0, layout)) {
      return false;
    }
  }
  if (config_.start_rsf_on_connect) {
    if (!sendCommandWithLayout(CommandType::kStartRsf, nullptr, 0, layout)) {
      return false;
    }
  }
  return true;
}

// The dialect the startup commands are framed in. While detection is running
// this walks the candidate list; with detection off the configured layout is
// authoritative.
const FrameLayout& Client::startupLayout() const {
  if (!config_.parser.auto_detect_layout || probe_layouts_.empty()) {
    return parser_.layout();
  }
  return probe_layouts_[probe_index_ % probe_layouts_.size()];
}

void Client::probeLayoutIfStalled() {
  if (config_.layout_probe_interval.count() <= 0 || !config_.parser.auto_detect_layout) {
    return;
  }
  if (!config_.start_streaming_on_connect && !config_.start_rsf_on_connect) {
    return;
  }
  if (probe_layouts_.size() < 2) {
    return;
  }
  // Once frames have been decoded the dialect is known to be understood by both
  // ends, so a gap in the stream is the sensor pausing and not a startup
  // command that was framed wrongly. Probing on from here would re-send
  // START_STREAMING in dialects this firmware does not accept every time the
  // stream goes quiet for longer than the probe interval, which over a long run
  // means a steady trickle of commands and the WARN replies they provoke.
  if (parser_.layoutResolved()) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_frame_time_ < config_.layout_probe_interval) {
    return;
  }

  // Nothing has been decoded since connecting. The sensor may not have
  // understood the startup commands because they were framed in the wrong
  // dialect, which the receive path cannot detect while the stream is silent.
  probe_index_ = (probe_index_ + 1) % probe_layouts_.size();
  const FrameLayout& layout = probe_layouts_[probe_index_];
  last_frame_time_ = now;

  // The next dialect is tried on a new connection, not this one. A command
  // framed in a dialect the sensor does not speak has a length field it reads
  // byte-swapped, which leaves it waiting for a payload of some absurd size;
  // everything sent afterwards is swallowed as that payload and no further
  // command is ever seen. Observed on an RSF-X001 speaking the legacy dialect:
  // one specification-dialect command at the head of the connection, and the
  // sensor stays silent no matter which dialect follows it.
  if (config_.auto_reconnect) {
    log(LogLevel::kWarn, "no data yet, reconnecting to send the startup commands with " +
                             toString(layout));
    closeSocket(false);
    next_connect_attempt_ = now;  // the probe is deliberate, so retry at once
    return;
  }

  log(LogLevel::kWarn, "no data yet, re-sending the startup commands with " + toString(layout));
  sendStartupCommands(layout);
}

// ******************** Dispatch ********************

namespace {

// Moves every point's acquisition time by `shift_ns`, keeping a cloud whose
// header has been restamped internally consistent.
void shiftPointTimes(PointCloud& cloud, std::int64_t shift_ns) {
  if (shift_ns == 0) {
    return;
  }
  for (PointXYZIT& point : cloud.points) {
    const auto original = static_cast<std::int64_t>(
        static_cast<std::uint64_t>(point.sec) * Timestamp::kNanosPerSecond + point.nsec);
    const std::int64_t moved = original + shift_ns;
    const Timestamp t =
        Timestamp::fromNanoseconds(moved > 0 ? static_cast<std::uint64_t>(moved) : 0);
    point.sec = t.sec;
    point.nsec = t.nsec;
  }
}

}  // namespace

// Follows the sensor-to-host offset using the smallest (arrival - sensor stamp)
// seen in each window. Transport latency only ever adds to that difference, so
// the minimum of a window is the sample least polluted by it.
void Client::updateClockOffset(const Timestamp& sensor_stamp) {
  const auto arrival = static_cast<std::int64_t>(receive_stamp_.toNanoseconds());
  const auto sensor = static_cast<std::int64_t>(sensor_stamp.toNanoseconds());
  const std::int64_t sample = arrival - sensor;

  if (!clock_offset_valid_) {
    // Warm-up. Any single sample is an overestimate, since transport latency
    // only adds to (arrival - sensor stamp), so taking the first one and
    // correcting later walks the published stamps backwards. Settle on a
    // minimum first; clockOffsetReady() says when that has happened.
    if (warmup_start_.isZero()) {
      warmup_start_ = receive_stamp_;
      offset_window_min_ = sample;
    } else if (sample < offset_window_min_) {
      offset_window_min_ = sample;
    }
    const auto since_start = static_cast<std::int64_t>(receive_stamp_.toNanoseconds()) -
                             static_cast<std::int64_t>(warmup_start_.toNanoseconds());
    if (since_start < kOffsetWarmupNs) {
      return;
    }
    clock_offset_ns_ = offset_window_min_;
    offset_window_start_ = receive_stamp_;
    clock_offset_valid_ = true;
    return;
  }

  if (sample < offset_window_min_) {
    offset_window_min_ = sample;
  }

  const auto window_start = static_cast<std::int64_t>(offset_window_start_.toNanoseconds());
  if (arrival - window_start < kOffsetWindowNs) {
    return;
  }

  const std::int64_t delta = offset_window_min_ - clock_offset_ns_;
  if (delta > kOffsetJumpNs || delta < -kOffsetJumpNs) {
    // A step this large is a clock being set on one side, not drift.
    clock_offset_ns_ = offset_window_min_;
  } else if (delta > kOffsetSlewNs) {
    clock_offset_ns_ += kOffsetSlewNs;
  } else if (delta < -kOffsetSlewNs) {
    clock_offset_ns_ -= kOffsetSlewNs;
  } else {
    clock_offset_ns_ = offset_window_min_;
  }

  offset_window_min_ = sample;
  offset_window_start_ = receive_stamp_;
}

Timestamp Client::stampFor(const FrameView& frame) {
  // receive_stamp_ is zero until the first read completes, and a frame with no
  // usable wire stamp has nothing to shift; fall back to the wire value rather
  // than handing out an epoch timestamp.
  if (config_.stamp_source == StampSource::kSensor || receive_stamp_.isZero()) {
    return frame.header.stamp;
  }
  if (frame.header.stamp.isZero()) {
    return receive_stamp_;
  }

  updateClockOffset(frame.header.stamp);
  if (!clock_offset_valid_) {
    return frame.header.stamp;
  }

  const auto shifted =
      static_cast<std::int64_t>(frame.header.stamp.toNanoseconds()) + clock_offset_ns_;
  return Timestamp::fromNanoseconds(shifted > 0 ? static_cast<std::uint64_t>(shifted) : 0);
}

void Client::handleOdometry(const FrameView& frame) {
  if (!callbacks_.on_odometry) {
    return;
  }
  Odometry odometry;
  if (!decode::odometry(frame.payload, frame.payload_size, odometry)) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.decode_errors;
    return;
  }
  odometry.stamp = stampFor(frame);
  odometry.sensor_stamp = frame.header.stamp;
  odometry.source = frame.dataType();
  callbacks_.on_odometry(odometry);
}

void Client::handleNavSatFix(const FrameView& frame) {
  if (!callbacks_.on_nav_sat_fix) {
    return;
  }
  NavSatFix fix;
  if (!decode::navSatFix(frame.payload, frame.payload_size, fix)) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.decode_errors;
    return;
  }
  fix.stamp = stampFor(frame);
  fix.sensor_stamp = frame.header.stamp;
  fix.source = frame.dataType();
  callbacks_.on_nav_sat_fix(fix);
}

void Client::handleTextStatus(const FrameView& frame) {
  const DataType type = frame.dataType();
  const bool is_stability =
      type == DataType::kSwitchOdomState || type == DataType::kSwitchFixState;

  if (is_stability ? !callbacks_.on_stability : !callbacks_.on_source) {
    return;
  }
  if (!decode::text(frame.payload, frame.payload_size, text_)) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.decode_errors;
    return;
  }

  TextStatus status;
  status.stamp = stampFor(frame);
  status.sensor_stamp = frame.header.stamp;
  status.source = type;
  status.text = text_;

  if (is_stability) {
    callbacks_.on_stability(status, parseStabilityState(text_));
  } else {
    callbacks_.on_source(status, parseSourceInfo(text_));
  }
}

void Client::dispatchData(const FrameView& frame) {
  switch (frame.dataType()) {
    case DataType::kUtmOdom:
    case DataType::kLioOdom:
    case DataType::kSwitchOdom:
      handleOdometry(frame);
      break;

    case DataType::kHokuyoCloud2:
      if (callbacks_.on_point_cloud) {
        if (decode::pointCloud(frame.payload, frame.payload_size, cloud_)) {
          cloud_.stamp = stampFor(frame);
          cloud_.sensor_stamp = frame.header.stamp;
          // Each point carries its own acquisition time, used for motion
          // compensation. Moving only the header would leave the message
          // describing two different clocks, so the points move with it.
          shiftPointTimes(cloud_, static_cast<std::int64_t>(cloud_.stamp.toNanoseconds()) -
                                      static_cast<std::int64_t>(frame.header.stamp.toNanoseconds()));
          callbacks_.on_point_cloud(cloud_);
        } else {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.decode_errors;
        }
      }
      break;

    case DataType::kImu:
      if (callbacks_.on_imu) {
        Imu imu;
        if (decode::imu(frame.payload, frame.payload_size, imu)) {
          imu.stamp = stampFor(frame);
          imu.sensor_stamp = frame.header.stamp;
          callbacks_.on_imu(imu);
        } else {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.decode_errors;
        }
      }
      break;

    case DataType::kFix:
    case DataType::kSwitchFix:
      handleNavSatFix(frame);
      break;

    case DataType::kGga:
      if (callbacks_.on_gga) {
        GgaSentence sentence;
        if (decode::gga(frame.payload, frame.payload_size, sentence)) {
          sentence.stamp = stampFor(frame);
          sentence.sensor_stamp = frame.header.stamp;
          callbacks_.on_gga(sentence);
        } else {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.decode_errors;
        }
      }
      break;

    case DataType::kRmc:
      if (callbacks_.on_rmc) {
        RmcSentence sentence;
        if (decode::rmc(frame.payload, frame.payload_size, sentence)) {
          sentence.stamp = stampFor(frame);
          sentence.sensor_stamp = frame.header.stamp;
          callbacks_.on_rmc(sentence);
        } else {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.decode_errors;
        }
      }
      break;

    case DataType::kZda:
      if (callbacks_.on_zda) {
        ZdaSentence sentence;
        if (decode::zda(frame.payload, frame.payload_size, sentence)) {
          sentence.stamp = stampFor(frame);
          sentence.sensor_stamp = frame.header.stamp;
          callbacks_.on_zda(sentence);
        } else {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.decode_errors;
        }
      }
      break;

    case DataType::kSwitchOdomState:
    case DataType::kSwitchOdomType:
    case DataType::kSwitchFixState:
    case DataType::kSwitchFixType:
      handleTextStatus(frame);
      break;

    case DataType::kDiagnosticsArray:
      if (callbacks_.on_diagnostics) {
        Diagnostics diagnostics;
        if (decode::diagnostics(frame.payload, frame.payload_size, diagnostics)) {
          diagnostics.stamp = stampFor(frame);
          diagnostics.sensor_stamp = frame.header.stamp;
          callbacks_.on_diagnostics(diagnostics);
        } else {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.decode_errors;
        }
      }
      break;
  }
}

void Client::dispatch(const FrameView& frame) {
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.frames_received;
    if (frame.isData() && isKnownDataType(frame.header.sub_type)) {
      ++stats_.data_type_counts[frame.header.sub_type];
    }
  }

  if (callbacks_.on_frame) {
    callbacks_.on_frame(frame);
  }

  switch (frame.header.message_type) {
    case MessageType::kData:
      dispatchData(frame);
      break;

    case MessageType::kAck:
    case MessageType::kWarn: {
      std::string message;
      decode::text(frame.payload, frame.payload_size, message);
      if (frame.header.message_type == MessageType::kWarn) {
        log(LogLevel::kWarn, "sensor warning: " + message);
      }
      if (callbacks_.on_response) {
        callbacks_.on_response(frame.header.message_type, message);
      }
      break;
    }

    case MessageType::kCmd:
      // A command echoed back by the sensor is not expected; ignore it rather
      // than treating the stream as corrupt.
      break;
  }
}

// ******************** Receive loop ********************

bool Client::spinOnce(std::chrono::milliseconds timeout) {
  if (!socket_.isOpen()) {
    if (!config_.auto_reconnect) {
      return false;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now < next_connect_attempt_) {
      const auto wait = std::min(timeout, std::chrono::duration_cast<std::chrono::milliseconds>(
                                              next_connect_attempt_ - now));
      std::this_thread::sleep_for(wait);
      return true;
    }

    next_connect_attempt_ = now + config_.reconnect_interval;
    connect();
    return true;
  }

  std::size_t received = 0;
  const IoStatus status =
      socket_.receive(receive_buffer_.data(), receive_buffer_.size(), received, timeout);

  switch (status) {
    case IoStatus::kOk:
      // Read once here rather than per frame: every frame completed by this
      // batch of bytes arrived at the same instant, and sharing one reading
      // keeps their stamps ordered exactly as the wire delivered them.
      receive_stamp_ = Timestamp::now();
      break;

    case IoStatus::kTimeout:
      probeLayoutIfStalled();
      return true;

    case IoStatus::kClosed:
    case IoStatus::kError:
      log(LogLevel::kError, "connection lost: " + socket_.lastError());
      closeSocket(false);
      {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        ++stats_.disconnects;
      }
      next_connect_attempt_ = std::chrono::steady_clock::now() + config_.reconnect_interval;
      return config_.auto_reconnect;
  }

  parser_.append(receive_buffer_.data(), received);
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.bytes_received += received;
  }

  bool decoded_any = false;
  FrameView frame;
  while (parser_.next(frame)) {
    decoded_any = true;
    dispatch(frame);
  }

  {
    const ParserStats& parser_stats = parser_.stats();
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.crc_errors = parser_stats.crc_errors;
    stats_.resyncs = parser_stats.resyncs;
  }

  if (decoded_any) {
    last_frame_time_ = std::chrono::steady_clock::now();
  } else {
    probeLayoutIfStalled();
  }

  return true;
}

void Client::run() {
  while (running_.load()) {
    if (!spinOnce(config_.receive_timeout)) {
      break;
    }
  }
  running_.store(false);
}

void Client::start() {
  if (running_.exchange(true)) {
    return;
  }
  thread_ = std::thread(&Client::run, this);
}

void Client::stop() {
  // The receive loop wakes up every receive_timeout, so it observes the flag
  // without the socket having to be torn down underneath it. That keeps the
  // connection usable for the shutdown commands issued by disconnect().
  running_.store(false);
  if (thread_.joinable()) {
    thread_.join();
  }
}

ClientStats Client::stats() const {
  std::lock_guard<std::mutex> lock(stats_mutex_);
  return stats_;
}

}  // namespace rsf
