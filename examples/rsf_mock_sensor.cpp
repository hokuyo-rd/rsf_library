// rsf_mock_sensor - stands in for an RSF-X001 so that clients can be developed
// and tested without hardware.
//
// SPDX-License-Identifier: Apache-2.0
//
// Listens on a TCP port, waits for a client, and streams synthetic data at the
// rates the specification lists for each type. The moving parts are:
//
//   1. fill a typed struct from rsf/types.hpp;
//   2. rsf::encode::* turns it into a payload;
//   3. rsf::encodeFrame() wraps that in a header and CRC;
//   4. write the bytes to the socket.
//
// Commands arriving from the client are parsed with the same rsf::FrameParser
// the client uses, and answered with an ACK. Streaming only starts once
// START_STREAMING has been received, so the sensor state machine of section 3.4
// is reproduced as well.
//
//   rsf_mock_sensor [--port 10940] [--rate 1.0] [--points 28800]
//                   [--layout spec|legacy] [--drop-crc N]

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <cstring>
#include <csignal>
#include <string>
#include <thread>
#include <vector>

#include "rsf/rsf.hpp"

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  ifdef _MSC_VER
#    pragma comment(lib, "Ws2_32.lib")
#  endif
using SocketHandle = SOCKET;
static const SocketHandle kInvalidSocket = INVALID_SOCKET;
#else
#  include <arpa/inet.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <sys/socket.h>
#  include <unistd.h>
using SocketHandle = int;
static const SocketHandle kInvalidSocket = -1;
#  ifndef MSG_NOSIGNAL
#    define MSG_NOSIGNAL 0
#  endif
#endif

namespace {

std::atomic<bool> g_stop{false};

void handleSignal(int) {
  g_stop.store(true);
}

void closeSocket(SocketHandle handle) {
  if (handle == kInvalidSocket) {
    return;
  }
#ifdef _WIN32
  ::closesocket(handle);
#else
  ::close(handle);
#endif
}

struct Options {
  std::uint16_t port = rsf::kDefaultPort;
  double rate = 1.0;          // scales every output frequency
  std::size_t points = 28800;  // points per point cloud
  rsf::FrameLayout layout = rsf::specificationLayout();
  int drop_crc = 0;  // corrupt every n-th frame, to exercise resynchronisation
  // Offset applied to every outgoing timestamp, in seconds. Reproduces a sensor
  // whose clock is not synchronised with the host - the RSF-X001 runs about
  // 0.7 s behind when it has no GNSS fix - so that a client's handling of that
  // can be exercised without waiting for the hardware to misbehave.
  double clock_skew = 0.0;
  bool help = false;
};

// ******************** Synthetic payloads ********************

// A slow circle, so that a viewer has something recognisable to draw.
rsf::Odometry makeOdometry(double t, rsf::DataType source) {
  rsf::Odometry odometry;
  odometry.source = source;
  odometry.position.x = static_cast<float>(std::cos(t * 0.2) * 10.0);
  odometry.position.y = static_cast<float>(std::sin(t * 0.2) * 10.0);
  odometry.position.z = 0.35f;

  const double yaw = t * 0.2 + 1.5707963;
  odometry.orientation.x = 0.0f;
  odometry.orientation.y = 0.0f;
  odometry.orientation.z = static_cast<float>(std::sin(yaw * 0.5));
  odometry.orientation.w = static_cast<float>(std::cos(yaw * 0.5));

  odometry.linear_velocity.x = 2.0f;
  odometry.angular_velocity.z = 0.2f;

  // A plausible diagonal so that covariance handling can be exercised.
  odometry.pose_covariance[0] = 0.05f;
  odometry.pose_covariance[7] = 0.05f;
  odometry.pose_covariance[14] = 0.10f;
  odometry.velocity_covariance[0] = 0.01f;
  return odometry;
}

rsf::Imu makeImu(double t) {
  rsf::Imu imu;
  imu.angular_velocity.x = static_cast<float>(std::sin(t) * 0.02);
  imu.angular_velocity.y = static_cast<float>(std::cos(t) * 0.02);
  imu.angular_velocity.z = 0.2f;
  imu.linear_acceleration.x = 0.1f;
  imu.linear_acceleration.y = 0.0f;
  imu.linear_acceleration.z = 9.81f;
  return imu;
}

// One revolution of a 3D-LiDAR: a ring of points with a vertical sweep.
rsf::PointCloud makePointCloud(double t, std::size_t count, const rsf::Timestamp& stamp) {
  rsf::PointCloud cloud;
  cloud.stamp = stamp;
  cloud.points.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    const double azimuth = (static_cast<double>(i) / static_cast<double>(count)) * 6.2831853 * 16.0;
    const double elevation = std::sin(static_cast<double>(i) * 0.31) * 0.25;
    const double range = 8.0 + std::sin(azimuth * 3.0 + t) * 2.0;

    rsf::PointXYZIT& point = cloud.points[i];
    point.x = static_cast<float>(std::cos(azimuth) * range);
    point.y = static_cast<float>(std::sin(azimuth) * range);
    point.z = static_cast<float>(elevation * range);
    point.intensity = static_cast<float>(80.0 + std::sin(azimuth) * 40.0);
    point.sec = stamp.sec;
    point.nsec = stamp.nsec;
  }
  return cloud;
}

rsf::NavSatFix makeFix(double t, rsf::DataType source) {
  rsf::NavSatFix fix;
  fix.source = source;
  // Circling near Hokuyo's Osaka office, in decimal degrees.
  fix.latitude = 34.6937000 + std::sin(t * 0.2) * 0.0001;
  fix.longitude = 135.5023000 + std::cos(t * 0.2) * 0.0001;
  fix.altitude = 40.5;
  fix.position_covariance[0] = 2.5;
  fix.position_covariance[4] = 2.5;
  fix.position_covariance[8] = 9.0;
  fix.status = static_cast<std::int8_t>(rsf::FixStatus::kGbasFix);
  fix.service = rsf::kServiceGps | rsf::kServiceGlonass;
  fix.position_covariance_type = static_cast<std::uint8_t>(rsf::CovarianceType::kDiagonalKnown);
  return fix;
}

// GGA carries latitude as ddmm.mmmm, so the decimal degrees have to be folded
// back into that form here.
double toNmeaDegreesMinutes(double degrees) {
  const double magnitude = std::fabs(degrees);
  const double whole = std::floor(magnitude);
  return whole * 100.0 + (magnitude - whole) * 60.0;
}

rsf::GgaSentence makeGga(const rsf::NavSatFix& fix, double utc_hhmmss) {
  rsf::GgaSentence gga;
  gga.message_id = "$GPGGA";
  gga.utc_second = utc_hhmmss;
  gga.latitude = toNmeaDegreesMinutes(fix.latitude);
  gga.longitude = toNmeaDegreesMinutes(fix.longitude);
  gga.latitude_direction = fix.latitude >= 0.0 ? 'N' : 'S';
  gga.longitude_direction = fix.longitude >= 0.0 ? 'E' : 'W';
  gga.altitude_units = 'M';
  gga.undulation_units = 'M';
  gga.position_status = static_cast<std::uint32_t>(rsf::GgaQuality::kRtkFixed);
  gga.num_satellites = 21;
  gga.hdop = 0.8f;
  gga.altitude = 40.5f;
  gga.undulation = 36.7f;
  gga.diff_age = 3;
  gga.station_id = "0123";
  return gga;
}

rsf::RmcSentence makeRmc(const rsf::NavSatFix& fix, double utc_hhmmss, const std::string& date) {
  rsf::RmcSentence rmc;
  rmc.message_id = "$GPRMC";
  rmc.utc_second = utc_hhmmss;
  // Section 3.8.5 declares RMC latitude and longitude in degrees, unlike GGA.
  rmc.latitude = std::fabs(fix.latitude);
  rmc.longitude = std::fabs(fix.longitude);
  rmc.latitude_direction = fix.latitude >= 0.0 ? 'N' : 'S';
  rmc.longitude_direction = fix.longitude >= 0.0 ? 'E' : 'W';
  rmc.speed = 3.888;  // knots, about 2 m/s
  rmc.track = 92.5;
  rmc.date = date;
  rmc.magnetic_variation = 7.5;
  rmc.magnetic_variation_direction = 'W';
  rmc.status = 'V';  // unused by the sensor, fixed 'V'
  rmc.mode = static_cast<char>(rsf::RmcMode::kRtkFixed);
  return rmc;
}

rsf::ZdaSentence makeZda(std::uint32_t seconds_of_day) {
  rsf::ZdaSentence zda;
  zda.message_id = "$GPZDA";
  zda.utc_second = seconds_of_day;
  zda.day = 12;
  zda.month = 3;
  zda.year = 2026;
  zda.hour_offset_gmt = 0;
  zda.minute_offset_gmt = 0;
  return zda;
}

rsf::Diagnostics makeDiagnostics(std::uint64_t uptime, std::uint16_t port) {
  rsf::Diagnostics diagnostics;
  // The four address bytes travel in octet order, so 192.168.0.100 is
  // 0x64_00_A8_C0 when read back as a little-endian Uint32.
  diagnostics.ip_address_raw = 192u | (168u << 8) | (0u << 16) | (100u << 24);
  diagnostics.port = port;
  diagnostics.product_name = "RSF-X001";
  diagnostics.software_major = 1;
  diagnostics.software_minor = 0;
  diagnostics.software_patch = 3;
  diagnostics.device_id = "SN000042";
  diagnostics.device_status = 0;
  diagnostics.device_temperature = 47;
  diagnostics.cpu_usage = 33;
  diagnostics.elapsed_time = uptime;
  diagnostics.odometry_state = static_cast<std::uint8_t>(rsf::StabilityState::kNormal);
  diagnostics.odometry_type = static_cast<std::uint8_t>(rsf::SourceSelection::kLioSwitched);
  diagnostics.gnss_state = static_cast<std::uint8_t>(rsf::StabilityState::kGood);
  diagnostics.gnss_type = static_cast<std::uint8_t>(rsf::SourceSelection::kGnssSwitched);
  return diagnostics;
}

// ******************** Sensor ********************

class MockSensor {
 public:
  explicit MockSensor(const Options& options) : options_(options) {}

  ~MockSensor() {
    closeSocket(client_);
    closeSocket(listener_);
  }

  bool listen() {
    listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listener_ == kInvalidSocket) {
      std::fprintf(stderr, "socket() failed\n");
      return false;
    }

    const int reuse = 1;
    ::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse),
                 sizeof(reuse));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(options_.port);
    if (::bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
      std::fprintf(stderr, "bind() to port %u failed\n", static_cast<unsigned>(options_.port));
      return false;
    }
    if (::listen(listener_, 1) != 0) {
      std::fprintf(stderr, "listen() failed\n");
      return false;
    }
    return true;
  }

  bool accept() {
    closeSocket(client_);
    client_ = kInvalidSocket;

    std::printf("waiting for a client on port %u...\n", static_cast<unsigned>(options_.port));
    std::fflush(stdout);

    // Waiting in select() rather than in accept() itself, so that Ctrl-C is
    // noticed while no client has arrived. A blocking accept() would not do:
    // std::signal() installs the handler with SA_RESTART on Linux, so the call
    // resumes after the signal and g_stop is never read again.
    for (;;) {
      if (g_stop.load()) {
        return false;
      }

      fd_set readable;
      FD_ZERO(&readable);
      FD_SET(listener_, &readable);
      timeval slice{};
      slice.tv_usec = 200000;  // 200 ms, short enough to feel immediate

      const int ready = ::select(static_cast<int>(listener_) + 1, &readable, nullptr, nullptr,
                                 &slice);
      if (ready > 0) {
        break;
      }
      if (ready < 0) {
#ifndef _WIN32
        if (errno == EINTR) {
          continue;  // a signal arrived; the loop re-reads g_stop
        }
#endif
        return false;
      }
    }

    client_ = ::accept(listener_, nullptr, nullptr);
    if (client_ == kInvalidSocket) {
      return false;
    }

    const int yes = 1;
    ::setsockopt(client_, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&yes),
                 sizeof(yes));

    // A send timeout keeps writeAll() from parking forever on a client that has
    // stopped reading, which is the other way a Ctrl-C could go unnoticed.
#ifdef _WIN32
    const DWORD send_timeout = 200;
    ::setsockopt(client_, SOL_SOCKET, SO_SNDTIMEO,
                 reinterpret_cast<const char*>(&send_timeout), sizeof(send_timeout));
#else
    timeval send_timeout{};
    send_timeout.tv_usec = 200000;
    ::setsockopt(client_, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout));
#endif
    parser_.reset();
    streaming_ = false;
    estimating_ = false;
    frames_sent_ = 0;
    std::printf("client connected\n");
    std::fflush(stdout);
    return true;
  }

  // Sends one DATA frame. Returns false once the client has gone away.
  bool send(rsf::DataType type, const std::vector<std::uint8_t>& payload,
            const rsf::Timestamp& stamp) {
    const unsigned index = static_cast<unsigned>(type);
    rsf::encodeFrame(rsf::MessageType::kData, static_cast<std::uint8_t>(type), stamp,
                     sequence_[index]++, payload.empty() ? nullptr : payload.data(), payload.size(),
                     options_.layout, frame_);

    ++frames_sent_;

    // Optional corruption, so that a client's resynchronisation can be tested.
    if (options_.drop_crc > 0 && (frames_sent_ % options_.drop_crc) == 0) {
      frame_[frame_.size() - 1] ^= 0xFF;
    }

    return writeAll(frame_.data(), frame_.size());
  }

  // Consumes whatever the client has sent and applies the state transitions of
  // section 3.4. Non-blocking: returns false only on disconnect.
  bool pollCommands() {
    for (;;) {
      char buffer[1024];
      const int count = receiveNonBlocking(buffer, sizeof(buffer));
      if (count == 0) {
        return true;  // nothing pending
      }
      if (count < 0) {
        return false;  // closed
      }

      parser_.append(reinterpret_cast<const std::uint8_t*>(buffer), static_cast<std::size_t>(count));

      rsf::FrameView view;
      while (parser_.next(view)) {
        if (view.header.message_type != rsf::MessageType::kCmd) {
          continue;
        }
        const rsf::CommandType command = view.header.commandType();
        std::printf("received %s\n", rsf::toString(command));
        std::fflush(stdout);

        switch (command) {
          case rsf::CommandType::kStartStreaming:
            streaming_ = true;
            break;
          case rsf::CommandType::kStopStreaming:
            streaming_ = false;
            estimating_ = false;
            break;
          case rsf::CommandType::kStartRsf:
            estimating_ = true;
            break;
          case rsf::CommandType::kStopRsf:
            estimating_ = false;
            break;
          case rsf::CommandType::kResetRsf:
            estimating_ = true;
            break;
          default:
            break;
        }

        // Acknowledge, as the sensor does for every accepted command.
        rsf::encodeFrame(rsf::MessageType::kAck, view.header.sub_type, rsf::Timestamp::now(), 0,
                         nullptr, 0, options_.layout, frame_);
        if (!writeAll(frame_.data(), frame_.size())) {
          return false;
        }
      }
    }
  }

  bool streaming() const { return streaming_; }
  bool estimating() const { return estimating_; }
  std::uint64_t framesSent() const { return frames_sent_; }

 private:
  // True when the last send() failed only because the socket timeout expired or
  // a signal interrupted it, rather than because the client has gone.
  static bool wouldBlock() {
#ifdef _WIN32
    const int error = ::WSAGetLastError();
    return error == WSAETIMEDOUT || error == WSAEWOULDBLOCK || error == WSAEINTR;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
#endif
  }

  bool writeAll(const std::uint8_t* data, std::size_t size) {
    const char* cursor = reinterpret_cast<const char*>(data);
    std::size_t remaining = size;
    while (remaining > 0) {
#ifdef _WIN32
      const int written = ::send(client_, cursor, static_cast<int>(remaining), 0);
#else
      const ssize_t written = ::send(client_, cursor, remaining, MSG_NOSIGNAL);
#endif
      if (written <= 0) {
        if (wouldBlock() && !g_stop.load()) {
          continue;  // the client is not draining fast enough; keep trying
        }
        return false;
      }
      cursor += written;
      remaining -= static_cast<std::size_t>(written);
    }
    return true;
  }

  // Returns the byte count, 0 when nothing is pending, or -1 when closed.
  int receiveNonBlocking(char* buffer, std::size_t size) {
    fd_set readable;
    FD_ZERO(&readable);
    FD_SET(client_, &readable);
    timeval immediately{};

    const int ready =
        ::select(static_cast<int>(client_) + 1, &readable, nullptr, nullptr, &immediately);
    if (ready <= 0) {
      return 0;
    }

#ifdef _WIN32
    const int count = ::recv(client_, buffer, static_cast<int>(size), 0);
#else
    const ssize_t count = ::recv(client_, buffer, size, 0);
#endif
    if (count <= 0) {
      return -1;
    }
    return static_cast<int>(count);
  }

  Options options_;
  SocketHandle listener_ = kInvalidSocket;
  SocketHandle client_ = kInvalidSocket;
  rsf::FrameParser parser_;
  std::vector<std::uint8_t> frame_;
  std::uint32_t sequence_[rsf::kMaxDataType + 1] = {};
  std::uint64_t frames_sent_ = 0;
  bool streaming_ = false;
  bool estimating_ = false;
};

// ******************** Command line ********************

void printUsage(const char* program) {
  std::printf(
      "Usage: %s [options]\n"
      "\n"
      "  --port PORT      port to listen on (default %u)\n"
      "  --rate FACTOR    scale every output rate (default 1.0; 0.01 slows it right down)\n"
      "  --clock-skew S   shift every timestamp by S seconds, to imitate a sensor\n"
      "                   whose clock is not synchronised with the host\n"
      "  --points N       points per point cloud (default 28800)\n"
      "  --layout MODE    spec (default) or legacy wire dialect\n"
      "  --drop-crc N     corrupt every N-th frame, to exercise client resynchronisation\n"
      "  --help           show this message\n",
      program, static_cast<unsigned>(rsf::kDefaultPort));
}

bool parseArguments(int argc, char** argv, Options& options) {
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    const bool has_value = (i + 1) < argc;

    if (argument == "--help" || argument == "-h") {
      options.help = true;
      return true;
    } else if (argument == "--port" && has_value) {
      options.port = static_cast<std::uint16_t>(std::atoi(argv[++i]));
    } else if (argument == "--clock-skew" && has_value) {
      options.clock_skew = std::atof(argv[++i]);
    } else if (argument == "--rate" && has_value) {
      options.rate = std::atof(argv[++i]);
      if (options.rate <= 0.0) {
        options.rate = 1.0;
      }
    } else if (argument == "--points" && has_value) {
      options.points = static_cast<std::size_t>(std::atoi(argv[++i]));
    } else if (argument == "--drop-crc" && has_value) {
      options.drop_crc = std::atoi(argv[++i]);
    } else if (argument == "--layout" && has_value) {
      const std::string mode = argv[++i];
      if (mode == "legacy") {
        options.layout = rsf::legacyLayout();
      } else if (mode != "spec") {
        std::fprintf(stderr, "unknown --layout value: %s\n", mode.c_str());
        return false;
      }
    } else {
      std::fprintf(stderr, "unrecognised argument: %s\n\n", argument.c_str());
      printUsage(argv[0]);
      return false;
    }
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  if (!parseArguments(argc, argv, options)) {
    return 1;
  }
  if (options.help) {
    printUsage(argv[0]);
    return 0;
  }

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

#ifdef _WIN32
  WSADATA winsock_data;
  ::WSAStartup(MAKEWORD(2, 2), &winsock_data);
#endif

  MockSensor sensor(options);
  if (!sensor.listen()) {
    return 1;
  }

  std::printf("rsf_mock_sensor %s - %s dialect, %.2fx rate, %zu points per cloud\n",
              rsf::versionString(), rsf::toString(options.layout).c_str(), options.rate,
              options.points);

  while (!g_stop.load()) {
    if (!sensor.accept()) {
      break;
    }

    // Output rates from table 3-3. The loop ticks at the point cloud rate and
    // sends the 1 kHz streams in bursts, which is close enough to the real
    // timing to exercise a client properly. --rate only changes how fast the
    // clock runs, so the ratios between the streams stay correct.
    const double tick_seconds = 1.0 / (20.0 * options.rate);
    const int high_rate_per_tick = 1000 / 20;  // 1 kHz streams per 20 Hz tick
    const int ticks_per_second = 20;           // point cloud rate

    const auto started = std::chrono::steady_clock::now();
    std::vector<std::uint8_t> payload;
    std::uint64_t tick = 0;
    bool connected = true;

    while (connected && !g_stop.load()) {
      const auto now = std::chrono::steady_clock::now();
      const double t = std::chrono::duration<double>(now - started).count();
      rsf::Timestamp stamp = rsf::Timestamp::now();
      if (options.clock_skew != 0.0) {
        const double shifted = stamp.toSeconds() + options.clock_skew;
        stamp = rsf::Timestamp::fromNanoseconds(
            static_cast<std::uint64_t>(shifted > 0.0 ? shifted * 1e9 : 0.0));
      }

      if (!sensor.pollCommands()) {
        break;
      }

      if (sensor.streaming()) {
        // Sensor data: point cloud at 20 Hz, IMU at 1 kHz.
        rsf::encode::pointCloud(makePointCloud(t, options.points, stamp), payload);
        connected = connected && sensor.send(rsf::DataType::kHokuyoCloud2, payload, stamp);

        for (int i = 0; i < high_rate_per_tick && connected; ++i) {
          rsf::encode::imu(makeImu(t), payload);
          connected = sensor.send(rsf::DataType::kImu, payload, stamp);
        }

        // GNSS and diagnostics at 1 Hz.
        if (ticks_per_second > 0 && (tick % static_cast<std::uint64_t>(ticks_per_second)) == 0) {
          const std::uint32_t seconds_of_day = 45296 + static_cast<std::uint32_t>(t);
          const rsf::NavSatFix fix = makeFix(t, rsf::DataType::kFix);

          rsf::encode::navSatFix(fix, payload);
          connected = connected && sensor.send(rsf::DataType::kFix, payload, stamp);
          rsf::encode::gga(makeGga(fix, 123519.0), payload);
          connected = connected && sensor.send(rsf::DataType::kGga, payload, stamp);
          rsf::encode::rmc(makeRmc(fix, 123519.0, "120326"), payload);
          connected = connected && sensor.send(rsf::DataType::kRmc, payload, stamp);
          rsf::encode::zda(makeZda(seconds_of_day), payload);
          connected = connected && sensor.send(rsf::DataType::kZda, payload, stamp);

          rsf::encode::diagnostics(makeDiagnostics(static_cast<std::uint64_t>(t), options.port),
                                   payload);
          connected = connected && sensor.send(rsf::DataType::kDiagnosticsArray, payload, stamp);
        }
      }

      // Position estimation data, only while START_RSF is in effect.
      if (sensor.estimating()) {
        for (int i = 0; i < high_rate_per_tick && connected; ++i) {
          rsf::encode::odometry(makeOdometry(t, rsf::DataType::kSwitchOdom), payload);
          connected = sensor.send(rsf::DataType::kSwitchOdom, payload, stamp);
          rsf::encode::odometry(makeOdometry(t, rsf::DataType::kUtmOdom), payload);
          connected = connected && sensor.send(rsf::DataType::kUtmOdom, payload, stamp);
          rsf::encode::odometry(makeOdometry(t, rsf::DataType::kLioOdom), payload);
          connected = connected && sensor.send(rsf::DataType::kLioOdom, payload, stamp);

          rsf::encode::navSatFix(makeFix(t, rsf::DataType::kSwitchFix), payload);
          connected = connected && sensor.send(rsf::DataType::kSwitchFix, payload, stamp);
        }

        rsf::encode::text("normal", payload);
        connected = connected && sensor.send(rsf::DataType::kSwitchOdomState, payload, stamp);
        rsf::encode::text("LIO (switch)", payload);
        connected = connected && sensor.send(rsf::DataType::kSwitchOdomType, payload, stamp);
        rsf::encode::text("good", payload);
        connected = connected && sensor.send(rsf::DataType::kSwitchFixState, payload, stamp);
        rsf::encode::text("GNSS (switch)", payload);
        connected = connected && sensor.send(rsf::DataType::kSwitchFixType, payload, stamp);
      }

      ++tick;
      std::this_thread::sleep_for(std::chrono::duration<double>(tick_seconds));
    }

    std::printf("client disconnected after %llu frames\n",
                static_cast<unsigned long long>(sensor.framesSent()));
    std::fflush(stdout);
  }

#ifdef _WIN32
  ::WSACleanup();
#endif
  return 0;
}
