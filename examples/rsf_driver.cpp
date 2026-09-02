// rsf_driver - streaming sample for rsf_library.
//
// SPDX-License-Identifier: Apache-2.0
//
// Connects to an RSF-X001, starts streaming and position estimation, and shows
// what is arriving in a display that refreshes in place. It is intentionally
// the only place in this directory that formats data for a human: the library
// itself stays free of I/O so it can be reused by a ROS 2 node or a viewer
// backend.
//
//   rsf_driver [--host 192.168.0.100] [--port 10940] [--refresh 200]
//              [--scroll] [--decimate 100] [--no-rsf]
//              [--duration SECONDS] [--layout auto|spec|legacy]
//              [--record [CONFIG]] [--record-dir DIR]
//
// With --record the stream is also written out through rsf::Recorder, as a text
// log and a ROS 2 bag, while the display keeps running. The same configuration
// file works with the standalone rsf_recorder.
//
// The in-place display needs a terminal. When stdout is redirected to a file or
// a pipe the driver falls back to one line per message, so that a captured log
// stays readable instead of filling up with escape sequences.

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <csignal>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rsf/recorder.hpp"
#include "rsf/rsf.hpp"

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <io.h>
#  include <windows.h>
#else
#  include <sys/ioctl.h>
#  include <unistd.h>
#endif

namespace {

std::atomic<bool> g_stop{false};

void handleSignal(int) {
  g_stop.store(true);
}

struct Options {
  std::string host = rsf::kDefaultHost;
  std::uint16_t port = rsf::kDefaultPort;
  // Redraw period of the in-place display.
  int refresh_ms = 200;
  // One line per message instead of the in-place display.
  bool scroll = false;
  // Forces the in-place display even when stdout is not a terminal.
  bool force_inplace = false;
  // Scroll mode only: the IMU and odometry streams run at 1 kHz, so only every
  // n-th message is printed.
  unsigned decimate = 100;
  // Expand every field of the GNSS payloads (GGA, RMC, ZDA, FIX) underneath
  // their own row. Turned off by --compact, which restores the summary line.
  bool detail = true;
  bool start_rsf = true;
  double duration = 0.0;  // 0 runs until interrupted
  std::string layout = "auto";
  std::string stamp = "sensor";
  // Record while displaying. `record_config` may stay empty, in which case the
  // built-in defaults of rsf::RecorderConfig apply.
  bool record = false;
  std::string record_config;
  std::string record_dir;
  bool help = false;
};

// ******************** Terminal ********************

bool stdoutIsTerminal() {
#ifdef _WIN32
  return ::_isatty(::_fileno(stdout)) != 0;
#else
  return ::isatty(::fileno(stdout)) != 0;
#endif
}

// Older Windows consoles do not interpret escape sequences until asked to.
void enableVirtualTerminal() {
#ifdef _WIN32
  const HANDLE handle = ::GetStdHandle(STD_OUTPUT_HANDLE);
  if (handle == INVALID_HANDLE_VALUE) {
    return;
  }
  DWORD mode = 0;
  if (::GetConsoleMode(handle, &mode) != 0) {
    ::SetConsoleMode(handle, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
  }
#endif
}

void terminalSize(int& width, int& height) {
  width = 0;
  height = 0;
#ifdef _WIN32
  CONSOLE_SCREEN_BUFFER_INFO info;
  if (::GetConsoleScreenBufferInfo(::GetStdHandle(STD_OUTPUT_HANDLE), &info) != 0) {
    width = info.srWindow.Right - info.srWindow.Left + 1;
    height = info.srWindow.Bottom - info.srWindow.Top + 1;
  }
#else
  winsize size{};
  if (::ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) == 0) {
    width = size.ws_col;
    height = size.ws_row;
  }
#endif
  if (width < 40) {
    width = 120;  // the rows are laid out to fit this
  }
  if (height < 10) {
    height = 50;
  }
}

#if defined(__GNUC__)
#  define RSF_PRINTF_LIKE(fmt_index, first_arg) \
    __attribute__((format(printf, fmt_index, first_arg)))
#else
#  define RSF_PRINTF_LIKE(fmt_index, first_arg)
#endif

std::string format(const char* fmt, ...) RSF_PRINTF_LIKE(1, 2);

std::string format(const char* fmt, ...) {
  char buffer[512];
  va_list arguments;
  va_start(arguments, fmt);
  const int written = std::vsnprintf(buffer, sizeof(buffer), fmt, arguments);
  va_end(arguments);
  return written > 0 ? std::string(buffer, static_cast<std::size_t>(written)) : std::string();
}

std::string formatDuration(double seconds) {
  const int total = static_cast<int>(seconds);
  return format("%02d:%02d:%02d", total / 3600, (total / 60) % 60, total % 60);
}

// The 1 kHz data types, which are the ones scroll mode decimates.
bool isHighRate(rsf::DataType type) {
  const unsigned value = static_cast<unsigned>(type);
  return value >= static_cast<unsigned>(rsf::DataType::kImu) &&
         value <= static_cast<unsigned>(rsf::DataType::kSwitchFixType);
}

// ******************** GNSS field detail ********************

char printable(char c) {
  return (c >= 32 && c < 127) ? c : '?';
}

// C-42-04636 gives the UTC fields as "seconds" without saying whether that is
// seconds of day or the NMEA hhmmss.ss form, and the two are distinguishable in
// practice: a value at or above 86400 cannot be seconds of day. The raw value
// is always shown, with the plausible reading next to it.
std::string formatUtc(double value) {
  if (value >= 86400.0) {
    const int hhmmss = static_cast<int>(value);
    return format("%.3f (hhmmss %02d:%02d:%06.3f)", value, hhmmss / 10000, (hhmmss / 100) % 100,
                  value - (hhmmss / 100) * 100.0);
  }
  const int total = static_cast<int>(value);
  return format("%.3f (sec-of-day %02d:%02d:%02d)", value, total / 3600, (total / 60) % 60,
                total % 60);
}

// "ddmmyy" as transmitted by RMC.
std::string formatRmcDate(const std::string& date) {
  if (date.size() < 6) {
    return format("\"%s\"", date.c_str());
  }
  for (std::size_t i = 0; i < 6; ++i) {
    if (date[i] < '0' || date[i] > '9') {
      return format("\"%s\"", date.c_str());
    }
  }
  return format("\"%s\" = 20%c%c-%c%c-%c%c", date.c_str(), date[4], date[5], date[2], date[3],
                date[0], date[1]);
}

// Each builder returns the field dump for one payload. Element 0 goes into the
// LATEST column of that data type's own row, and the rest are printed directly
// underneath it, so the detail appears where the summary line used to be
// instead of in a separate block. Element 0 is therefore kept short: it starts
// at column 42, whereas the continuation lines start near the left margin.
std::vector<std::string> ggaDetail(const rsf::GgaSentence& gga) {
  std::vector<std::string> lines;
  lines.push_back(format("id=\"%s\" quality=%u %s sats=%u hdop=%.2f diff-age=%u s station=\"%s\"",
                         gga.message_id.c_str(), static_cast<unsigned>(gga.position_status),
                         gga.qualityName(), static_cast<unsigned>(gga.num_satellites),
                         static_cast<double>(gga.hdop), static_cast<unsigned>(gga.diff_age),
                         gga.station_id.c_str()));
  lines.push_back(format("utc=%s", formatUtc(gga.utc_second).c_str()));
  lines.push_back(format("lat=%14.7f %c = %12.7f deg   lon=%14.7f %c = %13.7f deg", gga.latitude,
                         printable(gga.latitude_direction), gga.latitudeDegrees(), gga.longitude,
                         printable(gga.longitude_direction), gga.longitudeDegrees()));
  lines.push_back(format("alt=%.3f %c (MSL)   undulation=%.3f %c (geoid separation)",
                         static_cast<double>(gga.altitude), printable(gga.altitude_units),
                         static_cast<double>(gga.undulation), printable(gga.undulation_units)));
  return lines;
}

std::vector<std::string> rmcDetail(const rsf::RmcSentence& rmc) {
  std::vector<std::string> lines;
  lines.push_back(format("id=\"%s\" mode=%c %s status=%c date=%s", rmc.message_id.c_str(),
                         printable(rmc.mode), rmc.modeName(), printable(rmc.status),
                         formatRmcDate(rmc.date).c_str()));
  lines.push_back(format("utc=%s", formatUtc(rmc.utc_second).c_str()));
  lines.push_back(format("lat=%14.7f %c = %12.7f deg   lon=%14.7f %c = %13.7f deg", rmc.latitude,
                         printable(rmc.latitude_direction), rmc.latitudeDegrees(), rmc.longitude,
                         printable(rmc.longitude_direction), rmc.longitudeDegrees()));
  lines.push_back(format("speed=%.3f kn = %.2f m/s   track=%.2f deg   mag-var=%.3f %c", rmc.speed,
                         rmc.speedMetersPerSecond(), rmc.track, rmc.magnetic_variation,
                         printable(rmc.magnetic_variation_direction)));
  return lines;
}

std::vector<std::string> zdaDetail(const rsf::ZdaSentence& zda) {
  std::vector<std::string> lines;
  lines.push_back(format("id=\"%s\" date=%04u-%02u-%02u utc=%u s (%02u:%02u:%02u) tz=%+03d:%02u",
                         zda.message_id.c_str(), static_cast<unsigned>(zda.year),
                         static_cast<unsigned>(zda.month), static_cast<unsigned>(zda.day),
                         static_cast<unsigned>(zda.utc_second),
                         static_cast<unsigned>(zda.utc_second / 3600),
                         static_cast<unsigned>((zda.utc_second / 60) % 60),
                         static_cast<unsigned>(zda.utc_second % 60),
                         static_cast<int>(zda.hour_offset_gmt),
                         static_cast<unsigned>(zda.minute_offset_gmt)));
  return lines;
}

std::vector<std::string> fixDetail(const rsf::NavSatFix& fix) {
  std::vector<std::string> lines;
  lines.push_back(format("lat=%12.7f deg  lon=%13.7f deg  alt=%.3f m (WGS84)", fix.latitude,
                         fix.longitude, fix.altitude));
  lines.push_back(format("status=%d %s   service=%s   cov-type=%u %s", static_cast<int>(fix.status),
                         rsf::toString(static_cast<rsf::FixStatus>(fix.status)),
                         rsf::gnssServiceToString(fix.service).c_str(),
                         static_cast<unsigned>(fix.position_covariance_type),
                         rsf::toString(
                             static_cast<rsf::CovarianceType>(fix.position_covariance_type))));
  lines.push_back(format("cov=[%.3f %.3f %.3f | %.3f %.3f %.3f | %.3f %.3f %.3f] m^2 (ENU n/e/u)",
                         fix.position_covariance[0], fix.position_covariance[1],
                         fix.position_covariance[2], fix.position_covariance[3],
                         fix.position_covariance[4], fix.position_covariance[5],
                         fix.position_covariance[6], fix.position_covariance[7],
                         fix.position_covariance[8]));
  return lines;
}

// ******************** Display ********************

// Keeps one row per data type and repaints them in place, so the terminal shows
// the current state of the stream rather than a transcript of it.
class Display {
 public:
  // The recorder is optional and only read for its statistics, so that the
  // display can show what is being written without owning it.
  void setRecorder(const rsf::Recorder* recorder) { recorder_ = recorder; }

  Display(const Options& options, const rsf::Client& client)
      : options_(options),
        client_(client),
        started_(std::chrono::steady_clock::now()),
        last_render_(started_),
        last_sample_(started_) {
    // An in-place display only makes sense on a terminal; a redirected stream
    // gets the scrolling transcript instead, unless it was asked for.
    scroll_ = options.scroll || (!stdoutIsTerminal() && !options.force_inplace);
    if (!scroll_) {
      enableVirtualTerminal();
      std::printf("\x1b[?25l");  // hide the cursor while repainting
    }
  }

  ~Display() { finish(); }

  bool scrollMode() const { return scroll_; }

  double elapsed() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
  }

  // Records the newest message of a data type. In scroll mode it prints a line
  // straight away; otherwise the text replaces the row's previous contents.
  void record(rsf::DataType type, const char* fmt, ...) RSF_PRINTF_LIKE(3, 4) {
    const unsigned index = static_cast<unsigned>(type);
    if (index > rsf::kMaxDataType) {
      return;
    }
    Row& row = rows_[index];
    ++row.count;

    if (scroll_ && isHighRate(type) &&
        (options_.decimate == 0 || (row.count % options_.decimate) != 0)) {
      return;
    }

    va_list arguments;
    va_start(arguments, fmt);
    std::vsnprintf(row.detail, sizeof(row.detail), fmt, arguments);
    va_end(arguments);

    if (scroll_) {
      std::printf("[%9.3f] %-18s %s\n", elapsed(), rsf::toString(type), row.detail);
    }
  }

  // The GNSS payloads are kept whole so that the detail panel can show every
  // field. They arrive at 1 Hz (SWITCH_FIX at 1 kHz), so the copy is cheap.
  void recordGga(const rsf::GgaSentence& gga) {
    gga_ = gga;
    has_gga_ = true;
    if (detailToScroll()) {
      emitDetail(rsf::DataType::kGga, ggaDetail(gga));
      return;
    }
    record(rsf::DataType::kGga, "lat=%12.7f lon=%13.7f alt=%8.3f sats=%2u hdop=%5.2f %s",
           gga.latitudeDegrees(), gga.longitudeDegrees(), static_cast<double>(gga.altitude),
           static_cast<unsigned>(gga.num_satellites), static_cast<double>(gga.hdop),
           gga.qualityName());
  }

  void recordRmc(const rsf::RmcSentence& rmc) {
    rmc_ = rmc;
    has_rmc_ = true;
    if (detailToScroll()) {
      emitDetail(rsf::DataType::kRmc, rmcDetail(rmc));
      return;
    }
    record(rsf::DataType::kRmc, "lat=%12.7f lon=%13.7f v=%5.2f m/s trk=%5.1f %s %s",
           rmc.latitudeDegrees(), rmc.longitudeDegrees(), rmc.speedMetersPerSecond(), rmc.track,
           rmc.date.c_str(), rmc.modeName());
  }

  void recordZda(const rsf::ZdaSentence& zda) {
    zda_ = zda;
    has_zda_ = true;
    if (detailToScroll()) {
      emitDetail(rsf::DataType::kZda, zdaDetail(zda));
      return;
    }
    record(rsf::DataType::kZda, "%04u-%02u-%02u utc=%u", static_cast<unsigned>(zda.year),
           static_cast<unsigned>(zda.month), static_cast<unsigned>(zda.day),
           static_cast<unsigned>(zda.utc_second));
  }

  void recordFix(const rsf::NavSatFix& fix) {
    if (fix.source == rsf::DataType::kSwitchFix) {
      switch_fix_ = fix;
      has_switch_fix_ = true;
    } else {
      fix_ = fix;
      has_fix_ = true;
    }
    // SWITCH_FIX runs at 1 kHz, so it keeps the compact row even in detail
    // mode; only the once-a-second FIX is expanded in the scrolling transcript.
    if (detailToScroll() && fix.source == rsf::DataType::kFix) {
      emitDetail(fix.source, fixDetail(fix));
      return;
    }
    record(fix.source, "lat=%12.7f lon=%13.7f alt=%8.3f status=%d %s", fix.latitude, fix.longitude,
           fix.altitude, static_cast<int>(fix.status), rsf::gnssServiceToString(fix.service).c_str());
  }

  // Connection changes, warnings and errors. They are kept in a small ring so
  // that the in-place display can show the most recent ones.
  void note(const char* label, const std::string& message) {
    if (scroll_) {
      std::printf("[%9.3f] %-18s %s\n", elapsed(), label, message.c_str());
      std::fflush(stdout);
      return;
    }
    if (notes_.size() == kNoteCount) {
      notes_.erase(notes_.begin());
    }
    notes_.push_back(format("[%9.3f] %-8s %s", elapsed(), label, message.c_str()));
  }

  // Repaints if the refresh period has elapsed. Cheap to call every loop.
  void renderIfDue() {
    const auto now = std::chrono::steady_clock::now();
    const double since_render = std::chrono::duration<double>(now - last_render_).count();
    if (since_render * 1000.0 < options_.refresh_ms) {
      return;
    }
    last_render_ = now;

    const double interval = std::chrono::duration<double>(now - last_sample_).count();
    if (interval > 0.0) {
      for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
        Row& row = rows_[i];
        row.rate = static_cast<double>(row.count - row.count_at_sample) / interval;
        row.count_at_sample = row.count;
      }
      const rsf::ClientStats stats = client_.stats();
      throughput_ = static_cast<double>(stats.bytes_received - bytes_at_sample_) / interval;
      bytes_at_sample_ = stats.bytes_received;
      last_sample_ = now;
    }

    if (scroll_) {
      printSummary();
    } else {
      paint();
    }
  }

  // Leaves the terminal usable: cursor restored, prompt below the display.
  void finish() {
    if (finished_) {
      return;
    }
    finished_ = true;
    if (!scroll_) {
      std::printf("\x1b[?25h");
    }
    std::fflush(stdout);
  }

 private:
  static constexpr std::size_t kNoteCount = 3;

  struct Row {
    std::uint64_t count = 0;
    std::uint64_t count_at_sample = 0;
    double rate = 0.0;
    char detail[256] = {0};
  };

  // Continuation lines are indented far enough to read as part of the row above
  // but not so far that the wide field dumps stop fitting on one line.
  static constexpr int kDetailIndent = 8;

  // True when a multi-line field dump replaces the single summary line.
  bool detailToScroll() const { return scroll_ && options_.detail; }

  void emitDetail(rsf::DataType type, const std::vector<std::string>& lines) {
    ++rows_[static_cast<unsigned>(type)].count;
    bool first = true;
    for (const std::string& line : lines) {
      if (first) {
        std::printf("[%9.3f] %-18s %s\n", elapsed(), rsf::toString(type), line.c_str());
        first = false;
      } else {
        std::printf("%*s%s\n", kDetailIndent + 5, "", line.c_str());
      }
    }
    std::fflush(stdout);
  }

  // Expanded fields for the data types that carry more than a row can hold.
  // Returns an empty list when nothing has arrived yet or detail is disabled,
  // in which case the row keeps its summary line.
  std::vector<std::string> detailFor(rsf::DataType type) const {
    if (!options_.detail) {
      return std::vector<std::string>();
    }
    switch (type) {
      case rsf::DataType::kGga:
        return has_gga_ ? ggaDetail(gga_) : std::vector<std::string>();
      case rsf::DataType::kRmc:
        return has_rmc_ ? rmcDetail(rmc_) : std::vector<std::string>();
      case rsf::DataType::kZda:
        return has_zda_ ? zdaDetail(zda_) : std::vector<std::string>();
      case rsf::DataType::kFix:
        return has_fix_ ? fixDetail(fix_) : std::vector<std::string>();
      case rsf::DataType::kSwitchFix:
        return has_switch_fix_ ? fixDetail(switch_fix_) : std::vector<std::string>();
      default:
        return std::vector<std::string>();
    }
  }

  std::vector<std::string> build() const {
    const rsf::ClientStats stats = client_.stats();
    std::vector<std::string> lines;

    lines.push_back(format("rsf_driver %s   %s:%u   up %s", rsf::versionString(),
                           options_.host.c_str(), static_cast<unsigned>(options_.port),
                           formatDuration(elapsed()).c_str()));
    lines.push_back(format("  state    %-12s  layout  %s", rsf::toString(client_.state()),
                           client_.layoutResolved() ? rsf::toString(client_.layout()).c_str()
                                                    : "detecting..."));
    lines.push_back(format("  traffic  %7.2f MB/s   total %8.2f MB   frames %" PRIu64,
                           throughput_ / 1e6, static_cast<double>(stats.bytes_received) / 1e6,
                           stats.frames_received));
    lines.push_back(format("  errors   crc %" PRIu64 "   resync %" PRIu64 "   decode %" PRIu64
                           "   reconnects %" PRIu64,
                           stats.crc_errors, stats.resyncs, stats.decode_errors,
                           stats.disconnects));
    if (recorder_ != nullptr) {
      const rsf::RecorderStats& recording = recorder_->stats();
      lines.push_back(format("  record   %" PRIu64 " msgs   %6.2f MB bag   %6.2f MB text   %s%s",
                             recording.total_recorded,
                             static_cast<double>(recording.bytes_mcap) / 1e6,
                             static_cast<double>(recording.bytes_text) / 1e6,
                             recorder_->directory().c_str(),
                             recording.finished ? "   (limits reached)" : ""));
    }
    lines.push_back(std::string());
    lines.push_back(format("  %-17s %9s %10s  %s", "DATA TYPE", "RATE", "COUNT", "LATEST"));

    bool any = false;
    for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
      const Row& row = rows_[i];
      if (row.count == 0) {
        continue;
      }
      any = true;

      // A payload with expanded fields puts its first line in the LATEST
      // column and the remainder directly underneath, so everything about that
      // data type stays in one place.
      const std::vector<std::string> detail = detailFor(static_cast<rsf::DataType>(i));
      lines.push_back(format("  %-17s %6.1f Hz %10" PRIu64 "  %s",
                             rsf::toString(static_cast<rsf::DataType>(i)), row.rate, row.count,
                             detail.empty() ? row.detail : detail.front().c_str()));
      for (std::size_t k = 1; k < detail.size(); ++k) {
        lines.push_back(format("%*s%s", kDetailIndent, "", detail[k].c_str()));
      }
    }
    if (!any) {
      lines.push_back("  (waiting for data...)");
    }

    if (!notes_.empty()) {
      lines.push_back(std::string());
      for (const std::string& note : notes_) {
        lines.push_back("  " + note);
      }
    }

    return lines;
  }

  void paint() {
    std::vector<std::string> lines = build();

    int terminal_width = 0;
    int terminal_height = 0;
    terminalSize(terminal_width, terminal_height);
    const std::size_t width = static_cast<std::size_t>(terminal_width);

    // Repainting relies on moving the cursor back up by exactly the number of
    // lines written, which only holds while the display fits on screen. Drop
    // the trailing sections rather than let the terminal scroll out from under
    // it: the notes go first, then the tail of the detail panel.
    const std::size_t max_lines = static_cast<std::size_t>(terminal_height) - 1;
    if (lines.size() > max_lines) {
      lines.resize(max_lines);
    }

    std::string out;
    out.reserve(4096);
    if (painted_lines_ > 0) {
      out += format("\x1b[%dA", painted_lines_);  // back to the top of the display
    }
    for (std::string& line : lines) {
      if (line.size() > width) {
        line.resize(width);
      }
      out += "\x1b[2K";  // erase the old contents of this line
      out += line;
      out += "\n";
    }
    out += "\x1b[0J";  // drop anything left over from a taller previous frame

    painted_lines_ = static_cast<int>(lines.size());
    std::fwrite(out.data(), 1, out.size(), stdout);
    std::fflush(stdout);
  }

  // Scroll mode keeps the old once-a-second summary line.
  void printSummary() {
    const rsf::ClientStats stats = client_.stats();
    std::printf("---- %7.1f s | %8.2f MB | %6.2f MB/s | frames %" PRIu64 " | crc-err %" PRIu64
                " | resync %" PRIu64 " | %s\n",
                elapsed(), static_cast<double>(stats.bytes_received) / 1e6, throughput_ / 1e6,
                stats.frames_received, stats.crc_errors, stats.resyncs,
                client_.layoutResolved() ? rsf::toString(client_.layout()).c_str() : "detecting");
    std::fflush(stdout);
  }

  const Options& options_;
  const rsf::Client& client_;
  std::chrono::steady_clock::time_point started_;
  std::chrono::steady_clock::time_point last_render_;
  std::chrono::steady_clock::time_point last_sample_;

  Row rows_[rsf::kMaxDataType + 1];
  std::vector<std::string> notes_;

  rsf::GgaSentence gga_;
  rsf::RmcSentence rmc_;
  rsf::ZdaSentence zda_;
  rsf::NavSatFix fix_;
  rsf::NavSatFix switch_fix_;
  bool has_gga_ = false;
  bool has_rmc_ = false;
  bool has_zda_ = false;
  bool has_fix_ = false;
  bool has_switch_fix_ = false;

  const rsf::Recorder* recorder_ = nullptr;
  double throughput_ = 0.0;
  std::uint64_t bytes_at_sample_ = 0;
  int painted_lines_ = 0;
  bool scroll_ = false;
  bool finished_ = false;
};

// ******************** Command line ********************

void printUsage(const char* program) {
  std::printf(
      "Usage: %s [options]\n"
      "\n"
      "  --host ADDRESS      sensor address (default %s)\n"
      "  --port PORT         sensor port (default %u)\n"
      "  --refresh MS        redraw period of the in-place display (default 200)\n"
      "  --scroll            print one line per message instead of redrawing in place\n"
      "  --inplace           force the in-place display even when stdout is redirected\n"
      "  --decimate N        scroll mode only: print one in N of the 1 kHz messages\n"
      "                      (default 100, 0 prints none)\n"
      "  --compact           summarise the GNSS payloads (GGA, RMC, ZDA, FIX) on one line\n"
      "                      each; by default every field is expanded under its own row\n"
      "  --no-rsf            stream sensor data only, without position estimation\n"
      "  --duration SECONDS  exit after this long (default: run until Ctrl-C)\n"
      "  --layout MODE       auto (default), spec, or legacy wire dialect\n"
      "  --stamp SOURCE      sensor (default) or receive; receive replaces the\n"
      "                      sensor timestamp with the host clock on arrival\n"
      "  --record [CONFIG]   also record the stream; CONFIG is a recorder\n"
      "                      configuration file, and without one the defaults\n"
      "                      record every data type (see config/recorder.yaml)\n"
      "  --record-dir DIR    override the output directory of the recording\n"
      "  --help              show this message\n"
      "\n"
      "The in-place display needs a terminal; when stdout is redirected the driver\n"
      "switches to --scroll automatically.\n",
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
    } else if (argument == "--refresh" && has_value) {
      options.refresh_ms = std::atoi(argv[++i]);
      if (options.refresh_ms < 20) {
        options.refresh_ms = 20;
      }
    } else if (argument == "--scroll") {
      options.scroll = true;
    } else if (argument == "--inplace") {
      options.force_inplace = true;
    } else if (argument == "--decimate" && has_value) {
      options.decimate = static_cast<unsigned>(std::atoi(argv[++i]));
    } else if (argument == "--compact") {
      options.detail = false;
    } else if (argument == "--no-rsf") {
      options.start_rsf = false;
    } else if (argument == "--duration" && has_value) {
      options.duration = std::atof(argv[++i]);
    } else if (argument == "--layout" && has_value) {
      options.layout = argv[++i];
    } else if (argument == "--stamp" && has_value) {
      options.stamp = argv[++i];
    } else if (argument == "--record") {
      options.record = true;
      // The configuration file is optional, so the next argument is only
      // consumed when it is not another option.
      if (has_value && argv[i + 1][0] != '-') {
        options.record_config = argv[++i];
      }
    } else if (argument == "--record-dir" && has_value) {
      options.record = true;
      options.record_dir = argv[++i];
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

  rsf::ClientConfig config;
  config.host = options.host;
  config.port = options.port;
  config.start_streaming_on_connect = true;
  config.start_rsf_on_connect = options.start_rsf;

  if (options.layout == "spec") {
    config.parser.layout = rsf::specificationLayout();
    config.parser.auto_detect_layout = false;
  } else if (options.layout == "legacy") {
    config.parser.layout = rsf::legacyLayout();
    config.parser.auto_detect_layout = false;
  } else if (options.layout != "auto") {
    std::fprintf(stderr, "unknown --layout value: %s\n", options.layout.c_str());
    return 1;
  }

  if (options.stamp == "receive") {
    config.stamp_source = rsf::StampSource::kReceive;
  } else if (options.stamp != "sensor") {
    std::fprintf(stderr, "unknown --stamp value: %s\n", options.stamp.c_str());
    return 1;
  }

  rsf::Client client(config);
  Display display(options, client);

  rsf::ClientCallbacks callbacks;

  callbacks.on_log = [&display](rsf::LogLevel level, const std::string& message) {
    display.note(rsf::toString(level), message);
  };

  callbacks.on_connection_state = [&display](rsf::ConnectionState state) {
    display.note("STATE", rsf::toString(state));
  };

  callbacks.on_response = [&display](rsf::MessageType type, const std::string& text) {
    display.note(rsf::toString(type), text);
  };

  callbacks.on_odometry = [&display](const rsf::Odometry& odometry) {
    const rsf::Vector3f rpy = rsf::toRollPitchYaw(odometry.orientation);
    // Speed over ground and yaw rate, which is what the row has space for.
    const double speed = std::sqrt(
        static_cast<double>(odometry.linear_velocity.x) * odometry.linear_velocity.x +
        static_cast<double>(odometry.linear_velocity.y) * odometry.linear_velocity.y);
    display.record(odometry.source, "pos=(%8.2f %8.2f %7.2f) rpy=(%6.3f %6.3f %6.3f) v=%5.2f w=%6.3f",
                   odometry.position.x, odometry.position.y, odometry.position.z, rpy.x, rpy.y,
                   rpy.z, speed, odometry.angular_velocity.z);
  };

  callbacks.on_point_cloud = [&display](const rsf::PointCloud& cloud) {
    float min_z = 0.0f;
    float max_z = 0.0f;
    if (!cloud.points.empty()) {
      min_z = max_z = cloud.points.front().z;
      for (const rsf::PointXYZIT& point : cloud.points) {
        min_z = point.z < min_z ? point.z : min_z;
        max_z = point.z > max_z ? point.z : max_z;
      }
    }
    display.record(rsf::DataType::kHokuyoCloud2, "points=%6zu  z=[%6.2f %6.2f]  stamp=%.3f",
                   cloud.points.size(), min_z, max_z, cloud.stamp.toSeconds());
  };

  callbacks.on_imu = [&display](const rsf::Imu& imu) {
    display.record(rsf::DataType::kImu, "w=(%7.3f %7.3f %7.3f) a=(%7.3f %7.3f %7.3f)",
                   imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z,
                   imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z);
  };

  callbacks.on_nav_sat_fix = [&display](const rsf::NavSatFix& fix) { display.recordFix(fix); };
  callbacks.on_gga = [&display](const rsf::GgaSentence& gga) { display.recordGga(gga); };
  callbacks.on_rmc = [&display](const rsf::RmcSentence& rmc) { display.recordRmc(rmc); };
  callbacks.on_zda = [&display](const rsf::ZdaSentence& zda) { display.recordZda(zda); };

  callbacks.on_stability = [&display](const rsf::TextStatus& status, rsf::StabilityState state) {
    display.record(status.source, "%-24s (%s)", status.text.c_str(), rsf::toString(state));
  };

  callbacks.on_source = [&display](const rsf::TextStatus& status, const rsf::SourceInfo& info) {
    display.record(status.source, "%-24s (using %s)", status.text.c_str(),
                   rsf::toString(info.kind));
  };

  callbacks.on_diagnostics = [&display](const rsf::Diagnostics& diagnostics) {
    // The product name is dropped: it is constant, and the row has to fit.
    display.record(rsf::DataType::kDiagnosticsArray,
                   "v%s %s %s %uC cpu=%u%% up=%" PRIu64 "s odom=%s/%s gnss=%s/%s",
                   diagnostics.softwareVersion().c_str(), diagnostics.device_id.c_str(),
                   diagnostics.healthy() ? "healthy" : "FAULT",
                   static_cast<unsigned>(diagnostics.device_temperature),
                   static_cast<unsigned>(diagnostics.cpu_usage), diagnostics.elapsed_time,
                   rsf::toString(diagnostics.odometryState()),
                   rsf::toString(diagnostics.odometrySource().kind),
                   rsf::toString(diagnostics.gnssState()),
                   rsf::toString(diagnostics.gnssSource().kind));
  };

  // The recorder wraps the callbacks above rather than replacing them, so the
  // display keeps showing the stream while it is written out.
  std::unique_ptr<rsf::Recorder> recorder;
  if (options.record) {
    rsf::RecorderConfig record_config;
    if (!options.record_config.empty()) {
      std::string error;
      if (!rsf::loadRecorderConfig(options.record_config, record_config, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
      }
    }
    if (!options.record_dir.empty()) {
      record_config.output_dir = options.record_dir;
    }

    recorder.reset(new rsf::Recorder(record_config));
    std::string error;
    if (!recorder->open(error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 1;
    }
    recorder->attach(callbacks);
    display.setRecorder(recorder.get());
    display.note("RECORD", "writing to " + recorder->directory());
  }

  client.setCallbacks(callbacks);

  if (display.scrollMode()) {
    std::printf("rsf_driver %s - streaming from %s:%u (Ctrl-C to stop)\n", rsf::versionString(),
                options.host.c_str(), static_cast<unsigned>(options.port));
  }

  // Driven from this thread rather than client.start(), so that Ctrl-C is
  // handled at a predictable point and the display owns the print ordering.
  while (!g_stop.load()) {
    if (!client.spinOnce(std::chrono::milliseconds(options.refresh_ms))) {
      break;
    }
    display.renderIfDue();
    if (options.duration > 0.0 && display.elapsed() >= options.duration) {
      break;
    }
  }

  client.disconnect();
  display.finish();

  const rsf::ClientStats stats = client.stats();
  std::printf("\nreceived %" PRIu64 " frames, %.2f MB, %" PRIu64 " CRC errors, %" PRIu64
              " resyncs\n",
              stats.frames_received, static_cast<double>(stats.bytes_received) / 1e6,
              stats.crc_errors, stats.resyncs);

  if (recorder) {
    display.setRecorder(nullptr);
    recorder->close();
    const rsf::RecorderStats& recording = recorder->stats();
    std::printf("recorded %" PRIu64 " of %" PRIu64 " messages to %s (%.2f MB bag, %.2f MB text)\n",
                recording.total_recorded, recording.total_seen, recorder->directory().c_str(),
                static_cast<double>(recording.bytes_mcap) / 1e6,
                static_cast<double>(recording.bytes_text) / 1e6);
  }
  return 0;
}
