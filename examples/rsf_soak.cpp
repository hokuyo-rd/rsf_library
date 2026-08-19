// rsf_soak - long-run stability harness for rsf_library.
//
// SPDX-License-Identifier: Apache-2.0
//
// Streams exactly like rsf_driver does, but instead of showing the data it
// watches the things that only go wrong after hours: memory that creeps up
// frame by frame, handles that are not given back after a reconnect, CPU that
// rises as a buffer grows, a stream that quietly stops without the socket
// closing, and the error counters of the parser.
//
//   rsf_soak [--host 192.168.0.100] [--port 10940] [--duration 8h]
//            [--interval 60] [--csv soak.csv] [--stall-timeout 5]
//            [--max-growth 1.0] [--max-handle-growth 1.0]
//            [--no-rsf] [--layout auto|spec|legacy] [--quiet]
//
// Every sample period one row is written to stdout and, when asked for, to a
// CSV file that can be plotted afterwards. At the end the samples are reduced
// to a verdict: the exit status is 0 when every check passed and 1 when one of
// them did not, so a soak run can be a build step rather than something a human
// has to read.
//
// The callbacks decode every payload, so the run exercises the decoders and the
// point cloud buffer rather than just the socket.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "rsf/rsf.hpp"

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#  include <psapi.h>
#  include <tlhelp32.h>
#else
#  include <dirent.h>
#  include <sys/resource.h>
#  include <unistd.h>
#  include <cstdio>
#endif

namespace {

std::atomic<bool> g_stop{false};

void handleSignal(int) {
  g_stop.store(true);
}

struct Options {
  std::string host = rsf::kDefaultHost;
  std::uint16_t port = rsf::kDefaultPort;
  // 0 runs until interrupted, which is what an overnight run wants.
  double duration = 0.0;
  double interval = 60.0;
  std::string csv_path;
  std::string layout = "auto";
  bool start_rsf = true;
  // A gap this long with the socket still open counts as a stall. The slowest
  // stream in the specification is 1 Hz, so anything above a couple of seconds
  // means the sensor stopped sending.
  double stall_timeout = 5.0;
  // Verdict thresholds. Memory is in MB per hour of the growth-sensitive
  // counter (private bytes on Windows, RSS elsewhere).
  double max_growth = 1.0;
  double max_handle_growth = 1.0;
  bool quiet = false;
  bool help = false;
};

// ******************** Process resources ********************

// What the operating system says this process is holding. Zeroed fields mean
// the platform could not answer, and the corresponding check is skipped.
struct ProcessSample {
  double rss_mb = 0.0;
  double peak_rss_mb = 0.0;
  // Committed private bytes on Windows, VmData on Linux. This is the number
  // that exposes a leak: the working set can also shrink under memory pressure.
  double private_mb = 0.0;
  unsigned handles = 0;
  unsigned threads = 0;
  double cpu_seconds = 0.0;
};

#ifdef _WIN32

std::uint64_t fileTimeTo100ns(const FILETIME& time) {
  ULARGE_INTEGER value;
  value.LowPart = time.dwLowDateTime;
  value.HighPart = time.dwHighDateTime;
  return value.QuadPart;
}

unsigned threadCount() {
  const HANDLE snapshot = ::CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD, 0);
  if (snapshot == INVALID_HANDLE_VALUE) {
    return 0;
  }
  const DWORD self = ::GetCurrentProcessId();
  unsigned count = 0;
  THREADENTRY32 entry{};
  entry.dwSize = sizeof(entry);
  if (::Thread32First(snapshot, &entry) != 0) {
    do {
      if (entry.th32OwnerProcessID == self) {
        ++count;
      }
    } while (::Thread32Next(snapshot, &entry) != 0);
  }
  ::CloseHandle(snapshot);
  return count;
}

bool sampleProcess(ProcessSample& out) {
  const HANDLE self = ::GetCurrentProcess();

  PROCESS_MEMORY_COUNTERS_EX counters{};
  counters.cb = sizeof(counters);
  if (::GetProcessMemoryInfo(self, reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters),
                             sizeof(counters)) == 0) {
    return false;
  }
  out.rss_mb = static_cast<double>(counters.WorkingSetSize) / 1e6;
  out.peak_rss_mb = static_cast<double>(counters.PeakWorkingSetSize) / 1e6;
  out.private_mb = static_cast<double>(counters.PrivateUsage) / 1e6;

  DWORD handles = 0;
  if (::GetProcessHandleCount(self, &handles) != 0) {
    out.handles = static_cast<unsigned>(handles);
  }
  out.threads = threadCount();

  FILETIME creation{}, exited{}, kernel{}, user{};
  if (::GetProcessTimes(self, &creation, &exited, &kernel, &user) != 0) {
    out.cpu_seconds = static_cast<double>(fileTimeTo100ns(kernel) + fileTimeTo100ns(user)) / 1e7;
  }
  return true;
}

#else

// Reads one "VmRSS:  1234 kB" style line out of /proc/self/status.
double statusValueMb(const char* key) {
  std::FILE* file = std::fopen("/proc/self/status", "r");
  if (file == nullptr) {
    return 0.0;
  }
  const std::size_t key_length = std::strlen(key);
  char line[256];
  double megabytes = 0.0;
  while (std::fgets(line, sizeof(line), file) != nullptr) {
    if (std::strncmp(line, key, key_length) == 0) {
      megabytes = std::atof(line + key_length) / 1000.0;  // the value is in kB
      break;
    }
  }
  std::fclose(file);
  return megabytes;
}

unsigned statusValueCount(const char* key) {
  return static_cast<unsigned>(statusValueMb(key) * 1000.0 + 0.5);
}

// Open file descriptors stand in for Windows handles: a socket that is not
// closed on reconnect shows up here.
unsigned descriptorCount() {
  DIR* directory = ::opendir("/proc/self/fd");
  if (directory == nullptr) {
    return 0;
  }
  unsigned count = 0;
  while (::readdir(directory) != nullptr) {
    ++count;
  }
  ::closedir(directory);
  return count > 2 ? count - 2 : count;  // "." and ".."
}

bool sampleProcess(ProcessSample& out) {
  out.rss_mb = statusValueMb("VmRSS:");
  out.peak_rss_mb = statusValueMb("VmHWM:");
  out.private_mb = statusValueMb("VmData:");
  out.threads = statusValueCount("Threads:");
  out.handles = descriptorCount();

  rusage usage{};
  if (::getrusage(RUSAGE_SELF, &usage) == 0) {
    out.cpu_seconds = static_cast<double>(usage.ru_utime.tv_sec) + usage.ru_utime.tv_usec / 1e6 +
                      static_cast<double>(usage.ru_stime.tv_sec) + usage.ru_stime.tv_usec / 1e6;
    if (out.peak_rss_mb == 0.0) {
      out.peak_rss_mb = static_cast<double>(usage.ru_maxrss) / 1000.0;  // kB on Linux
    }
  }
  return out.rss_mb > 0.0 || out.cpu_seconds > 0.0;
}

#endif

// ******************** Samples ********************

struct Sample {
  double elapsed = 0.0;  // seconds since the run started
  ProcessSample process;
  double cpu_percent = 0.0;
  std::uint64_t frames = 0;
  std::uint64_t bytes = 0;
  double frame_rate = 0.0;
  double throughput_mb = 0.0;  // MB/s over the sample period
  std::uint64_t crc_errors = 0;
  std::uint64_t resyncs = 0;
  std::uint64_t decode_errors = 0;
  std::uint64_t disconnects = 0;
  // Reconnects that happened inside this sample period. The period that
  // contains one is not comparable with the rest, because part of it was spent
  // with no socket at all.
  std::uint64_t disconnect_delta = 0;
  std::uint64_t stalls = 0;
  double longest_stall = 0.0;
  bool connected = false;
};

// Least squares slope of y against x, in y-units per x-unit. Returns 0 when
// there is nothing to fit, so a short run simply reports no trend.
double slope(const std::vector<double>& x, const std::vector<double>& y) {
  const std::size_t count = std::min(x.size(), y.size());
  if (count < 3) {
    return 0.0;
  }
  double sum_x = 0.0, sum_y = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    sum_x += x[i];
    sum_y += y[i];
  }
  const double mean_x = sum_x / static_cast<double>(count);
  const double mean_y = sum_y / static_cast<double>(count);

  double covariance = 0.0;
  double variance = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    const double dx = x[i] - mean_x;
    covariance += dx * (y[i] - mean_y);
    variance += dx * dx;
  }
  return variance > 0.0 ? covariance / variance : 0.0;
}

std::string formatDuration(double seconds) {
  const long long total = static_cast<long long>(seconds);
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%02lld:%02lld:%02lld", total / 3600, (total / 60) % 60,
                total % 60);
  return std::string(buffer);
}

// ******************** Monitor ********************

// Owns the counters that the callbacks feed and turns the raw client statistics
// into the per-period rates that a soak run is judged on.
class Monitor {
 public:
  Monitor(const Options& options, const rsf::Client& client)
      : options_(options), client_(client) {
    const auto now = std::chrono::steady_clock::now();
    started_ = now;
    last_sample_ = now;
    last_data_ = now;
    sampleProcess(previous_process_);
    previous_cpu_seconds_ = previous_process_.cpu_seconds;

    if (!options_.csv_path.empty()) {
      csv_ = std::fopen(options_.csv_path.c_str(), "w");
      if (csv_ != nullptr) {
        std::fprintf(csv_,
                     "elapsed_s,connected,rss_mb,private_mb,peak_rss_mb,handles,threads,cpu_pct,"
                     "frames,frame_rate_hz,bytes,throughput_mb_s,cloud_hz,imu_hz,odom_hz,fix_hz,"
                     "points_last,crc_errors,resyncs,decode_errors,disconnects,"
                     "reconnects_in_period,stalls,longest_stall_s\n");
        std::fflush(csv_);
      } else {
        std::fprintf(stderr, "warning: could not open %s for writing\n", options_.csv_path.c_str());
      }
    }
  }

  ~Monitor() {
    if (csv_ != nullptr) {
      std::fclose(csv_);
    }
  }

  Monitor(const Monitor&) = delete;
  Monitor& operator=(const Monitor&) = delete;

  double elapsed() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
  }

  void notePoints(std::size_t count) { last_points_ = count; }

  void noteLog(rsf::LogLevel level, const std::string& message) {
    if (level == rsf::LogLevel::kError || level == rsf::LogLevel::kWarn) {
      ++log_warnings_;
      if (!options_.quiet) {
        std::printf("[%9.1f] %-5s %s\n", elapsed(), rsf::toString(level), message.c_str());
        std::fflush(stdout);
      }
    }
  }

  // ACK and WARN replies. A sensor that accepts the socket but never answers a
  // command looks exactly like one that is streaming nothing, and only this
  // counter tells the two apart.
  void noteResponse(rsf::MessageType type, const std::string& text) {
    if (type == rsf::MessageType::kWarn) {
      ++sensor_warnings_;
    } else {
      ++acknowledgements_;
    }
    // ACKs only arrive in reply to a command, so printing them is not noisy.
    if (!options_.quiet) {
      std::printf("[%9.1f] %-5s %s\n", elapsed(), rsf::toString(type), text.c_str());
      std::fflush(stdout);
    }
  }

  void noteState(rsf::ConnectionState state) {
    if (!options_.quiet) {
      std::printf("[%9.1f] STATE %s\n", elapsed(), rsf::toString(state));
      std::fflush(stdout);
    }
    // A reconnect restarts stall accounting: the gap while the socket was down
    // is a disconnect, and is already counted as one.
    if (state == rsf::ConnectionState::kConnected) {
      last_data_ = std::chrono::steady_clock::now();
      in_stall_ = false;
    }
  }

  // Called once per spin. Watches for a stream that stops without the socket
  // closing, which no client statistic would otherwise show.
  void tick() {
    const auto now = std::chrono::steady_clock::now();
    const std::uint64_t frames = client_.stats().frames_received;
    if (frames != frames_at_tick_) {
      frames_at_tick_ = frames;
      if (in_stall_) {
        const double gap = std::chrono::duration<double>(now - last_data_).count();
        longest_stall_ = std::max(longest_stall_, gap);
        if (!options_.quiet) {
          std::printf("[%9.1f] STALL recovered after %.1f s\n", elapsed(), gap);
          std::fflush(stdout);
        }
        in_stall_ = false;
      }
      last_data_ = now;
      return;
    }

    if (!client_.isConnected() || in_stall_) {
      return;
    }
    const double gap = std::chrono::duration<double>(now - last_data_).count();
    if (gap >= options_.stall_timeout) {
      in_stall_ = true;
      ++stalls_;
      longest_stall_ = std::max(longest_stall_, gap);
      std::printf("[%9.1f] STALL no data for %.1f s while connected\n", elapsed(), gap);
      std::fflush(stdout);
    }
  }

  bool sampleDue() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - last_sample_).count() >=
           options_.interval;
  }

  // Takes one row: process resources, client counters and the rates since the
  // previous row.
  void sample() {
    const auto now = std::chrono::steady_clock::now();
    const double period = std::chrono::duration<double>(now - last_sample_).count();
    last_sample_ = now;
    if (period <= 0.0) {
      return;
    }

    const rsf::ClientStats stats = client_.stats();

    Sample row;
    row.elapsed = std::chrono::duration<double>(now - started_).count();
    sampleProcess(row.process);
    row.cpu_percent = (row.process.cpu_seconds - previous_cpu_seconds_) / period * 100.0;
    previous_cpu_seconds_ = row.process.cpu_seconds;

    row.frames = stats.frames_received;
    row.bytes = stats.bytes_received;
    row.frame_rate = static_cast<double>(stats.frames_received - frames_at_sample_) / period;
    row.throughput_mb = static_cast<double>(stats.bytes_received - bytes_at_sample_) / period / 1e6;
    row.crc_errors = stats.crc_errors;
    row.resyncs = stats.resyncs;
    row.decode_errors = stats.decode_errors;
    row.disconnects = stats.disconnects;
    row.disconnect_delta = stats.disconnects - disconnects_at_sample_;
    disconnects_at_sample_ = stats.disconnects;
    row.stalls = stalls_;
    row.longest_stall = longest_stall_;
    row.connected = client_.isConnected();

    const double cloud_hz = typeRate(stats, rsf::DataType::kHokuyoCloud2, period);
    const double imu_hz = typeRate(stats, rsf::DataType::kImu, period);
    const double odom_hz = typeRate(stats, rsf::DataType::kSwitchOdom, period);
    const double fix_hz = typeRate(stats, rsf::DataType::kFix, period);
    for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
      counts_at_sample_[i] = stats.data_type_counts[i];
    }
    frames_at_sample_ = stats.frames_received;
    bytes_at_sample_ = stats.bytes_received;

    if (!options_.quiet) {
      std::printf(
          "[%9.1f] %-9s rss %7.1f MB  priv %7.1f MB  handles %4u  thr %3u  cpu %5.1f%%  "
          "%7.1f fps  %5.2f MB/s  cloud %5.1f  imu %6.1f  crc %" PRIu64 "  resync %" PRIu64
          "  reconn %" PRIu64 "\n",
          row.elapsed, row.connected ? "connected" : "DOWN", row.process.rss_mb,
          row.process.private_mb, row.process.handles, row.process.threads, row.cpu_percent,
          row.frame_rate, row.throughput_mb, cloud_hz, imu_hz, row.crc_errors, row.resyncs,
          row.disconnects);
      std::fflush(stdout);
    }

    if (csv_ != nullptr) {
      std::fprintf(csv_,
                   "%.1f,%d,%.3f,%.3f,%.3f,%u,%u,%.2f,%" PRIu64 ",%.2f,%" PRIu64
                   ",%.4f,%.2f,%.2f,%.2f,%.2f,%zu,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
                   ",%" PRIu64 ",%" PRIu64 ",%.1f\n",
                   row.elapsed, row.connected ? 1 : 0, row.process.rss_mb, row.process.private_mb,
                   row.process.peak_rss_mb, row.process.handles, row.process.threads,
                   row.cpu_percent, row.frames, row.frame_rate, row.bytes, row.throughput_mb,
                   cloud_hz, imu_hz, odom_hz, fix_hz, last_points_, row.crc_errors, row.resyncs,
                   row.decode_errors, row.disconnects, row.disconnect_delta, row.stalls,
                   row.longest_stall);
      std::fflush(csv_);  // a run that is killed still leaves everything it had
    }

    samples_.push_back(row);
  }

  const std::vector<Sample>& samples() const { return samples_; }
  std::uint64_t stalls() const { return stalls_; }
  double longestStall() const { return longest_stall_; }
  std::uint64_t logWarnings() const { return log_warnings_; }
  std::uint64_t acknowledgements() const { return acknowledgements_; }
  std::uint64_t sensorWarnings() const { return sensor_warnings_; }

 private:
  double typeRate(const rsf::ClientStats& stats, rsf::DataType type, double period) const {
    const unsigned index = static_cast<unsigned>(type);
    return static_cast<double>(stats.data_type_counts[index] - counts_at_sample_[index]) / period;
  }

  const Options& options_;
  const rsf::Client& client_;

  std::chrono::steady_clock::time_point started_;
  std::chrono::steady_clock::time_point last_sample_;
  std::chrono::steady_clock::time_point last_data_;

  ProcessSample previous_process_;
  double previous_cpu_seconds_ = 0.0;

  std::uint64_t frames_at_sample_ = 0;
  std::uint64_t bytes_at_sample_ = 0;
  std::uint64_t disconnects_at_sample_ = 0;
  std::uint64_t counts_at_sample_[rsf::kMaxDataType + 1] = {};
  std::uint64_t frames_at_tick_ = 0;

  std::uint64_t stalls_ = 0;
  double longest_stall_ = 0.0;
  bool in_stall_ = false;
  std::uint64_t log_warnings_ = 0;
  std::uint64_t acknowledgements_ = 0;
  std::uint64_t sensor_warnings_ = 0;
  std::size_t last_points_ = 0;

  std::vector<Sample> samples_;
  std::FILE* csv_ = nullptr;
};

// ******************** Verdict ********************

struct Check {
  const char* name;
  bool passed;
  std::string detail;
};

// A memory or handle trend below this span is reported but not judged.
constexpr double kMinimumTrendHours = 0.5;
// Growth smaller than this is the allocator and the operating system moving
// around, not a leak: a leak in a 4 kHz stream shows up far above it.
constexpr double kMemoryNoiseMb = 2.0;
constexpr double kHandleNoise = 8.0;

// Reduces the samples to the handful of numbers that say whether the run was
// stable, ignoring the first samples so that start-up allocation and the
// operating system settling the working set are not read as a trend.
std::vector<Check> evaluate(const Options& options, const Monitor& monitor,
                            const rsf::ClientStats& stats, double elapsed) {
  std::vector<Check> checks;
  const std::vector<Sample>& samples = monitor.samples();

  // At least three points are needed for a slope, and the first tenth of the
  // run (minimum one sample) is warm-up.
  const std::size_t warmup = samples.size() > 10 ? samples.size() / 10 : 1;
  std::vector<double> hours, private_mb, rss_mb, handles;
  for (std::size_t i = warmup; i < samples.size(); ++i) {
    hours.push_back(samples[i].elapsed / 3600.0);
    private_mb.push_back(samples[i].process.private_mb);
    rss_mb.push_back(samples[i].process.rss_mb);
    handles.push_back(static_cast<double>(samples[i].process.handles));
  }

  char buffer[256];

  // A trend is only trusted once it has had time to appear: over a few minutes
  // a single handle, or one page of memory, extrapolates to an alarming figure
  // that says nothing. Below that span the numbers are still reported, but as
  // information rather than as a verdict.
  const double span_hours = hours.size() >= 3 ? hours.back() - hours.front() : 0.0;
  const bool trend_is_meaningful = span_hours >= kMinimumTrendHours;

  if (hours.size() >= 3) {
    const bool use_private = private_mb.front() > 0.0;
    const double memory_slope = use_private ? slope(hours, private_mb) : slope(hours, rss_mb);
    const double first = use_private ? private_mb.front() : rss_mb.front();
    const double last = use_private ? private_mb.back() : rss_mb.back();
    // Two conditions have to agree before a run is failed: a slope above the
    // limit, and an absolute rise bigger than the jitter of the allocator.
    const bool memory_grew =
        memory_slope > options.max_growth && (last - first) > kMemoryNoiseMb;
    std::snprintf(buffer, sizeof(buffer), "%+.3f MB/h (%.1f -> %.1f MB, limit %+.3f MB/h)%s",
                  memory_slope, first, last, options.max_growth,
                  trend_is_meaningful ? "" : " - run too short to judge");
    checks.push_back({"memory", !trend_is_meaningful || !memory_grew, buffer});

    const double handle_slope = slope(hours, handles);
    const bool handles_grew = handle_slope > options.max_handle_growth &&
                              (handles.back() - handles.front()) > kHandleNoise;
    std::snprintf(buffer, sizeof(buffer), "%+.3f handles/h (%.0f -> %.0f, limit %+.3f/h)%s",
                  handle_slope, handles.front(), handles.back(), options.max_handle_growth,
                  trend_is_meaningful ? "" : " - run too short to judge");
    checks.push_back({"handles", !trend_is_meaningful || !handles_grew, buffer});
  } else {
    checks.push_back({"memory", true, "not enough samples for a trend (run longer)"});
  }

  // Thread count is fixed by construction: nothing in the library spawns a
  // thread per connection, so any growth is a leak.
  if (!samples.empty()) {
    unsigned min_threads = samples.front().process.threads;
    unsigned max_threads = min_threads;
    for (const Sample& sample : samples) {
      min_threads = std::min(min_threads, sample.process.threads);
      max_threads = std::max(max_threads, sample.process.threads);
    }
    std::snprintf(buffer, sizeof(buffer), "%u..%u over the run", min_threads, max_threads);
    checks.push_back({"threads", max_threads <= min_threads, buffer});
  }

  std::snprintf(buffer, sizeof(buffer), "%" PRIu64 " stalls, longest %.1f s (timeout %.1f s)",
                monitor.stalls(), monitor.longestStall(), options.stall_timeout);
  checks.push_back({"data flow", monitor.stalls() == 0, buffer});

  std::snprintf(buffer, sizeof(buffer), "%" PRIu64 " decode errors out of %" PRIu64 " frames",
                stats.decode_errors, stats.frames_received);
  checks.push_back({"decoding", stats.decode_errors == 0, buffer});

  // Reconnects are only a failure when they were not asked for: a harness that
  // restarts the sensor expects them, so this is reported and not judged.
  std::snprintf(buffer, sizeof(buffer),
                "%" PRIu64 " reconnects, %" PRIu64 " connect attempts (informational)",
                stats.disconnects, stats.connect_attempts);
  checks.push_back({"connection", true, buffer});

  const double per_million = stats.frames_received > 0
                                 ? static_cast<double>(stats.crc_errors) * 1e6 /
                                       static_cast<double>(stats.frames_received)
                                 : 0.0;
  std::snprintf(buffer, sizeof(buffer),
                "%" PRIu64 " rejected frames, %" PRIu64 " resyncs (%.2f per million frames)",
                stats.crc_errors, stats.resyncs, per_million);
  checks.push_back({"framing", true, buffer});

  // The frame rate is compared against the median of the run rather than an
  // absolute figure, because it depends on which streams the sensor is sending.
  if (samples.size() >= 3) {
    std::vector<double> rates;
    std::size_t skipped = 0;
    for (std::size_t i = 1; i < samples.size(); ++i) {
      // A period that contains a reconnect was partly spent with no socket, so
      // its rate says nothing about steadiness. The reconnect itself is
      // reported by the connection line.
      if (samples[i].disconnect_delta > 0) {
        ++skipped;
        continue;
      }
      if (samples[i].connected) {
        rates.push_back(samples[i].frame_rate);
      }
    }
    if (rates.size() >= 3) {
      std::vector<double> sorted = rates;
      std::sort(sorted.begin(), sorted.end());
      const double median = sorted[sorted.size() / 2];
      const double lowest = sorted.front();
      const bool steady = median <= 0.0 || lowest >= median * 0.5;
      std::snprintf(buffer, sizeof(buffer),
                    "median %.1f fps, lowest steady sample %.1f fps (%zu periods with a "
                    "reconnect skipped)",
                    median, lowest, skipped);
      checks.push_back({"throughput", steady, buffer});
    }
  }

  std::snprintf(buffer, sizeof(buffer), "%s of streaming", formatDuration(elapsed).c_str());
  checks.push_back({"duration", true, buffer});

  return checks;
}

// ******************** Command line ********************

// Accepts a bare number of seconds or a suffixed form: 90s, 30m, 8h, 2d.
bool parseDuration(const char* text, double& seconds) {
  char* end = nullptr;
  const double value = std::strtod(text, &end);
  if (end == text || value < 0.0) {
    return false;
  }
  double scale = 1.0;
  if (end != nullptr && *end != '\0') {
    switch (*end) {
      case 's': scale = 1.0; break;
      case 'm': scale = 60.0; break;
      case 'h': scale = 3600.0; break;
      case 'd': scale = 86400.0; break;
      default: return false;
    }
    if (end[1] != '\0') {
      return false;
    }
  }
  seconds = value * scale;
  return true;
}

void printUsage(const char* program) {
  std::printf(
      "Usage: %s [options]\n"
      "\n"
      "  --host ADDRESS         sensor address (default %s)\n"
      "  --port PORT            sensor port (default %u)\n"
      "  --duration SPEC        how long to run: 3600, 90s, 30m, 8h, 2d\n"
      "                         (default: until Ctrl-C)\n"
      "  --interval SECONDS     sample period (default 60)\n"
      "  --csv PATH             also write every sample to this file\n"
      "  --stall-timeout SEC    no data for this long while connected is a stall\n"
      "                         (default 5)\n"
      "  --max-growth MB        memory growth allowed per hour (default 1.0)\n"
      "  --max-handle-growth N  handle growth allowed per hour (default 1.0)\n"
      "  --no-rsf               stream sensor data only, without position estimation\n"
      "  --layout MODE          auto (default), spec, or legacy wire dialect\n"
      "  --quiet                only print the final report\n"
      "  --help                 show this message\n"
      "\n"
      "Exit status is 0 when every check passed and 1 when one of them did not.\n",
      program, rsf::kDefaultHost, static_cast<unsigned>(rsf::kDefaultPort));
}

bool parseArguments(int argc, char** argv, Options& options) {
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    const bool has_value = (i + 1) < argc;

    if (argument == "--help" || argument == "-h") {
      options.help = true;
      return true;
    } else if (argument == "--host" && has_value) {
      options.host = argv[++i];
    } else if (argument == "--port" && has_value) {
      options.port = static_cast<std::uint16_t>(std::atoi(argv[++i]));
    } else if (argument == "--duration" && has_value) {
      if (!parseDuration(argv[++i], options.duration)) {
        std::fprintf(stderr, "unrecognised --duration value: %s\n", argv[i]);
        return false;
      }
    } else if (argument == "--interval" && has_value) {
      options.interval = std::atof(argv[++i]);
      if (options.interval < 1.0) {
        options.interval = 1.0;
      }
    } else if (argument == "--csv" && has_value) {
      options.csv_path = argv[++i];
    } else if (argument == "--stall-timeout" && has_value) {
      options.stall_timeout = std::atof(argv[++i]);
    } else if (argument == "--max-growth" && has_value) {
      options.max_growth = std::atof(argv[++i]);
    } else if (argument == "--max-handle-growth" && has_value) {
      options.max_handle_growth = std::atof(argv[++i]);
    } else if (argument == "--no-rsf") {
      options.start_rsf = false;
    } else if (argument == "--layout" && has_value) {
      options.layout = argv[++i];
    } else if (argument == "--quiet") {
      options.quiet = true;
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
    return 2;
  }
  if (options.help) {
    printUsage(argv[0]);
    return 0;
  }

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  rsf::ClientConfig config;
  config.host = options.host;
  config.port = options.port;
  config.start_streaming_on_connect = true;
  config.start_rsf_on_connect = options.start_rsf;
  config.auto_reconnect = true;

  if (options.layout == "spec") {
    config.parser.layout = rsf::specificationLayout();
    config.parser.auto_detect_layout = false;
  } else if (options.layout == "legacy") {
    config.parser.layout = rsf::legacyLayout();
    config.parser.auto_detect_layout = false;
  } else if (options.layout != "auto") {
    std::fprintf(stderr, "unknown --layout value: %s\n", options.layout.c_str());
    return 2;
  }

  rsf::Client client(config);
  Monitor monitor(options, client);

  // Every payload is decoded and touched, so that the decoders, the point cloud
  // buffer and the string handling are all part of what is being soaked. The
  // accumulators exist to stop the compiler from removing that work.
  double sink = 0.0;
  std::size_t point_total = 0;

  rsf::ClientCallbacks callbacks;
  callbacks.on_log = [&monitor](rsf::LogLevel level, const std::string& message) {
    monitor.noteLog(level, message);
  };
  callbacks.on_connection_state = [&monitor](rsf::ConnectionState state) {
    monitor.noteState(state);
  };
  callbacks.on_response = [&monitor](rsf::MessageType type, const std::string& text) {
    monitor.noteResponse(type, text);
  };
  callbacks.on_odometry = [&sink](const rsf::Odometry& odometry) {
    sink += odometry.position.x + odometry.angular_velocity.z;
  };
  callbacks.on_point_cloud = [&monitor, &sink, &point_total](const rsf::PointCloud& cloud) {
    monitor.notePoints(cloud.points.size());
    point_total += cloud.points.size();
    if (!cloud.points.empty()) {
      sink += cloud.points.front().z + cloud.points.back().intensity;
    }
  };
  callbacks.on_imu = [&sink](const rsf::Imu& imu) {
    sink += imu.linear_acceleration.z;
  };
  callbacks.on_nav_sat_fix = [&sink](const rsf::NavSatFix& fix) { sink += fix.latitude; };
  callbacks.on_gga = [&sink](const rsf::GgaSentence& gga) { sink += gga.latitudeDegrees(); };
  callbacks.on_rmc = [&sink](const rsf::RmcSentence& rmc) { sink += rmc.speedMetersPerSecond(); };
  callbacks.on_zda = [&sink](const rsf::ZdaSentence& zda) { sink += zda.utc_second; };
  callbacks.on_stability = [&sink](const rsf::TextStatus& status, rsf::StabilityState) {
    sink += static_cast<double>(status.text.size());
  };
  callbacks.on_source = [&sink](const rsf::TextStatus& status, const rsf::SourceInfo&) {
    sink += static_cast<double>(status.text.size());
  };
  callbacks.on_diagnostics = [&sink](const rsf::Diagnostics& diagnostics) {
    sink += static_cast<double>(diagnostics.cpu_usage);
  };
  client.setCallbacks(callbacks);

  const std::string until = options.duration > 0.0 ? ", for " + formatDuration(options.duration)
                                                   : std::string(", until Ctrl-C");
  std::printf("rsf_soak %s - %s:%u, sampling every %.0f s%s\n", rsf::versionString(),
              options.host.c_str(), static_cast<unsigned>(options.port), options.interval,
              until.c_str());
  std::fflush(stdout);

  // Driven from this thread so that Ctrl-C lands between spins and the sampling
  // is never interleaved with a callback.
  while (!g_stop.load()) {
    if (!client.spinOnce(std::chrono::milliseconds(200))) {
      break;
    }
    monitor.tick();
    if (monitor.sampleDue()) {
      monitor.sample();
    }
    if (options.duration > 0.0 && monitor.elapsed() >= options.duration) {
      break;
    }
  }

  // A run shorter than one sample period would otherwise report nothing.
  if (monitor.samples().empty()) {
    monitor.sample();
  }

  const double elapsed = monitor.elapsed();
  client.disconnect();

  const rsf::ClientStats stats = client.stats();
  const std::vector<Check> checks = evaluate(options, monitor, stats, elapsed);

  std::printf("\n==== soak report ====\n");
  std::printf("  %s   %s:%u   %" PRIu64 " frames, %.2f GB, %zu cloud points\n",
              formatDuration(elapsed).c_str(), options.host.c_str(),
              static_cast<unsigned>(options.port), stats.frames_received,
              static_cast<double>(stats.bytes_received) / 1e9, point_total);
  std::printf("  mean %.1f frames/s, %.2f MB/s, %" PRIu64 " warnings from the client\n",
              elapsed > 0.0 ? static_cast<double>(stats.frames_received) / elapsed : 0.0,
              elapsed > 0.0 ? static_cast<double>(stats.bytes_received) / elapsed / 1e6 : 0.0,
              monitor.logWarnings());
  // A sensor that answers nothing at all is a wiring or state problem, not a
  // stability result, so the reply counts sit next to the traffic figures.
  std::printf("  sensor replies: %" PRIu64 " ACK, %" PRIu64 " WARN, for %" PRIu64
              " commands sent\n\n",
              monitor.acknowledgements(), monitor.sensorWarnings(), stats.commands_sent);

  bool passed = true;
  for (const Check& check : checks) {
    std::printf("  %-4s %-11s %s\n", check.passed ? "ok" : "FAIL", check.name, check.detail.c_str());
    passed = passed && check.passed;
  }

  std::printf("\n  per data type:\n");
  for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
    if (stats.data_type_counts[i] == 0) {
      continue;
    }
    std::printf("    %-18s %12" PRIu64 "  %8.1f Hz\n",
                rsf::toString(static_cast<rsf::DataType>(i)), stats.data_type_counts[i],
                elapsed > 0.0 ? static_cast<double>(stats.data_type_counts[i]) / elapsed : 0.0);
  }

  if (!options.csv_path.empty()) {
    std::printf("\n  samples written to %s\n", options.csv_path.c_str());
  }
  std::printf("\n  %s\n", passed ? "PASS" : "FAIL");
  std::fflush(stdout);

  // Keeps the accumulators alive without printing noise into the report.
  if (sink == 1.2345e-300) {
    std::printf(" ");
  }
  return passed ? 0 : 1;
}
