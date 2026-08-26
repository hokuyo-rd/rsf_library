// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/recorder.hpp"

#include "rsf/version.hpp"

#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#ifdef _WIN32
#  include <direct.h>
#else
#  include <sys/stat.h>
#  include <sys/types.h>
#endif

namespace rsf {
namespace {

bool makeDirectory(const std::string& path) {
  if (path.empty()) {
    return true;
  }
#ifdef _WIN32
  const int result = ::_mkdir(path.c_str());
#else
  const int result = ::mkdir(path.c_str(), 0775);
#endif
  if (result == 0) {
    return true;
  }
  return errno == EEXIST;
}

// Creates every component of a path, so that output_dir can name a directory
// that does not exist yet.
bool makeDirectories(const std::string& path) {
  std::string current;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const char c = path[i];
    current.push_back(c);
    if ((c == '/' || c == '\\') && current.size() > 1) {
      if (!makeDirectory(current.substr(0, current.size() - 1))) {
        return false;
      }
    }
  }
  return makeDirectory(path);
}

std::string join(const std::string& directory, const std::string& name) {
  if (directory.empty()) {
    return name;
  }
  const char last = directory[directory.size() - 1];
  if (last == '/' || last == '\\') {
    return directory + name;
  }
  return directory + "/" + name;
}

// The run name goes through strftime, so "rsf_%Y%m%d_%H%M%S" names a run by
// the moment it started.
std::string expandName(const std::string& pattern) {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
#ifdef _WIN32
  ::localtime_s(&local, &now);
#else
  ::localtime_r(&now, &local);
#endif
  char buffer[256];
  const std::size_t written = std::strftime(buffer, sizeof(buffer), pattern.c_str(), &local);
  if (written == 0) {
    return pattern;
  }
  return std::string(buffer, written);
}

std::string format(const char* fmt, ...) {
  char buffer[1024];
  va_list arguments;
  va_start(arguments, fmt);
  const int written = std::vsnprintf(buffer, sizeof(buffer), fmt, arguments);
  va_end(arguments);
  return written > 0 ? std::string(buffer, static_cast<std::size_t>(written)) : std::string();
}

std::string printableChar(char value) {
  return value == '\0' ? std::string("-") : std::string(1, value);
}

}  // namespace

// ******************** Construction ********************

Recorder::Recorder(const RecorderConfig& config) : config_(config) {}

Recorder::~Recorder() {
  close();
}

double Recorder::elapsed() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
}

bool Recorder::open(std::string& error) {
  if (open_) {
    return true;
  }
  if (!config_.text && !config_.mcap) {
    error = "neither text nor mcap output is enabled";
    return false;
  }

  bag_name_ = expandName(config_.name);
  if (bag_name_.empty()) {
    error = "the recording name is empty";
    return false;
  }

  directory_ = join(config_.output_dir, bag_name_);
  if (!makeDirectories(directory_)) {
    error = "could not create the directory " + directory_;
    return false;
  }

  if (config_.mcap) {
    mcap_path_ = join(directory_, bag_name_ + "_0.mcap");
    const std::string library = std::string("rsf_library ") + versionString();
    mcap_.setChunked(config_.chunked);
    if (!mcap_.open(mcap_path_, kMcapProfileRos2, library, error)) {
      return false;
    }
  }

  if (config_.text) {
    text_path_ = join(directory_, bag_name_ + ".log");
    text_file_ = std::fopen(text_path_.c_str(), "wb");
    if (text_file_ == nullptr) {
      error = "could not create " + text_path_;
      mcap_.close();
      return false;
    }
    std::fprintf(text_file_, "# rsf_library %s recorder\n", versionString());
    std::fprintf(text_file_, "# run %s\n", bag_name_.c_str());
    std::fprintf(text_file_, "# columns: <unix seconds> <DATA TYPE> <fields>\n");
    std::fflush(text_file_);
  }

  started_ = std::chrono::steady_clock::now();
  for (unsigned i = 0; i <= kMaxDataType; ++i) {
    states_[i] = RuleState{};
  }
  stats_ = RecorderStats{};
  first_log_time_ = 0;
  last_log_time_ = 0;
  open_ = true;
  updateFinished();
  return true;
}

void Recorder::close() {
  if (!open_) {
    return;
  }
  open_ = false;

  if (config_.mcap) {
    stats_.bytes_mcap = mcap_.bytesWritten();
    mcap_.close();
    writeMetadata();
  }
  if (text_file_ != nullptr) {
    std::fflush(text_file_);
    std::fclose(text_file_);
    text_file_ = nullptr;
  }
}

// ******************** Rules ********************

void Recorder::updateFinished() {
  if (config_.max_messages > 0 && stats_.total_recorded >= config_.max_messages) {
    stats_.finished = true;
    return;
  }
  if (config_.max_bytes > 0 && (stats_.bytes_mcap + stats_.bytes_text) >= config_.max_bytes) {
    stats_.finished = true;
    return;
  }
  if (config_.duration > 0.0 && elapsed() >= config_.duration) {
    stats_.finished = true;
    return;
  }

  // Otherwise the run is over once every enabled type has hit its own limit.
  // A type with no limit keeps it running for ever, which is what an unbounded
  // recording is.
  bool any_open = false;
  for (unsigned i = kMinDataType; i <= kMaxDataType; ++i) {
    const RecordRule& rule = config_.rules[i];
    if (!rule.enabled) {
      continue;
    }
    if (!states_[i].done) {
      any_open = true;
      break;
    }
  }
  stats_.finished = !any_open;
}

bool Recorder::accept(DataType type) {
  const unsigned index = static_cast<unsigned>(type);
  if (!open_ || index < kMinDataType || index > kMaxDataType) {
    return false;
  }

  const RecordRule& rule = config_.rules[index];
  RuleState& state = states_[index];

  ++state.seen;
  ++stats_.seen[index];
  ++stats_.total_seen;

  if (!rule.enabled || state.done || stats_.finished) {
    return false;
  }

  const auto now = std::chrono::steady_clock::now();
  const double since_start = std::chrono::duration<double>(now - started_).count();
  if (rule.start_delay > 0.0 && since_start < rule.start_delay) {
    return false;
  }

  if (!state.started) {
    state.started = true;
    state.first = now;
  } else if (rule.duration > 0.0) {
    const double since_first = std::chrono::duration<double>(now - state.first).count();
    if (since_first >= rule.duration) {
      state.done = true;
      updateFinished();
      return false;
    }
  }

  // Decimation counts the messages offered to this type after the delay, so
  // "one in 20" stays one in 20 regardless of when recording started.
  if (rule.decimate > 1 && (state.seen % rule.decimate) != 0) {
    return false;
  }

  if (rule.max_rate > 0.0 && state.recorded > 0) {
    const double since_last = std::chrono::duration<double>(now - state.last_recorded).count();
    if (since_last < 1.0 / rule.max_rate) {
      return false;
    }
  }

  if (!ensureChannel(type)) {
    return false;
  }

  state.last_recorded = now;
  ++state.recorded;
  ++stats_.recorded[index];
  ++stats_.total_recorded;

  if (rule.max_messages > 0 && state.recorded >= rule.max_messages) {
    state.done = true;
  }
  updateFinished();
  return true;
}

bool Recorder::ensureChannel(DataType type) {
  if (!config_.mcap) {
    return true;
  }
  const unsigned index = static_cast<unsigned>(type);
  if (states_[index].channel != 0) {
    return true;
  }

  const char* const type_name = ros2::typeName(type);
  if (type_name == nullptr || type_name[0] == '\0') {
    return false;
  }
  const std::uint16_t schema =
      mcap_.addSchema(type_name, kMcapEncodingRos2Msg, ros2::schemaText(type));
  if (schema == 0) {
    return false;
  }

  const RecordRule& rule = config_.rules[index];
  const std::string topic = rule.topic.empty() ? ros2::defaultTopic(type) : rule.topic;
  const std::uint16_t channel = mcap_.addChannel(topic, schema, kMcapEncodingCdr);
  if (channel == 0) {
    return false;
  }
  states_[index].channel = channel;
  return true;
}

// ******************** Writing ********************

void Recorder::writeMessage(DataType type, const Timestamp& stamp,
                            const std::vector<std::uint8_t>& cdr) {
  if (!config_.mcap) {
    return;
  }
  const unsigned index = static_cast<unsigned>(type);
  RuleState& state = states_[index];
  if (state.channel == 0) {
    return;
  }

  // rosbag2 schedules playback from log_time and reads a bag in the order the
  // messages were written, so log_time has to be the arrival time, exactly as
  // `ros2 bag record` writes it. The sensor stamp cannot serve: a stream that
  // has not got its time from GNSS yet sends a zero stamp, and the first
  // messages after a connection carry a stale one - a single message stamped
  // minutes before the run begins makes `ros2 bag play` sit out that whole gap
  // before it publishes anything, and it will not answer Ctrl+C while it does.
  // The sensor stamp is kept as publish_time, and the message header inside the
  // CDR payload still carries it untouched.
  std::uint64_t log_time = Timestamp::now().toNanoseconds();
  if (log_time < last_log_time_) {
    // A step back in the system clock must not make the bag unplayable either.
    log_time = last_log_time_;
  }
  const std::uint64_t publish_time = stamp.isZero() ? log_time : stamp.toNanoseconds();

  if (mcap_.write(state.channel, state.sequence++, log_time, publish_time, cdr.data(),
                  cdr.size())) {
    if (first_log_time_ == 0 || log_time < first_log_time_) {
      first_log_time_ = log_time;
    }
    if (log_time > last_log_time_) {
      last_log_time_ = log_time;
    }
    stats_.bytes_mcap = mcap_.bytesWritten();
  }
}

void Recorder::writeText(DataType type, const Timestamp& stamp, const std::string& line) {
  if (text_file_ == nullptr) {
    return;
  }
  const Timestamp when = stamp.isZero() ? Timestamp::now() : stamp;
  const int written = std::fprintf(text_file_, "%u.%09u %-17s %s\n", when.sec, when.nsec,
                                   toString(type), line.c_str());
  if (written > 0) {
    stats_.bytes_text += static_cast<std::uint64_t>(written);
  }
}

// ******************** Entry points ********************

void Recorder::recordOdometry(const Odometry& odometry) {
  if (!accept(odometry.source)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeOdometry(odometry, ros2::frameFor(odometry.source, config_.frames),
                         ros2::childFrame(odometry.source, config_.frames), scratch_);
    writeMessage(odometry.source, odometry.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(odometry.source, odometry.stamp,
              format("pos=(%.4f %.4f %.4f) quat=(%.6f %.6f %.6f %.6f) v=(%.4f %.4f %.4f) "
                     "w=(%.4f %.4f %.4f)",
                     odometry.position.x, odometry.position.y, odometry.position.z,
                     odometry.orientation.x, odometry.orientation.y, odometry.orientation.z,
                     odometry.orientation.w, odometry.linear_velocity.x, odometry.linear_velocity.y,
                     odometry.linear_velocity.z, odometry.angular_velocity.x,
                     odometry.angular_velocity.y, odometry.angular_velocity.z));
  }
}

void Recorder::recordPointCloud(const PointCloud& cloud) {
  if (!accept(DataType::kHokuyoCloud2)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodePointCloud(cloud, ros2::frameFor(DataType::kHokuyoCloud2, config_.frames),
                           scratch_);
    writeMessage(DataType::kHokuyoCloud2, cloud.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    // The points themselves are what the bag is for; the log records the shape
    // of each scan so that a gap or a truncated revolution is visible.
    float min_z = 0.0f;
    float max_z = 0.0f;
    if (!cloud.points.empty()) {
      min_z = max_z = cloud.points.front().z;
      for (const PointXYZIT& point : cloud.points) {
        min_z = point.z < min_z ? point.z : min_z;
        max_z = point.z > max_z ? point.z : max_z;
      }
    }
    writeText(DataType::kHokuyoCloud2, cloud.stamp,
              format("points=%zu z=[%.3f %.3f]", cloud.points.size(), static_cast<double>(min_z),
                     static_cast<double>(max_z)));
  }
}

void Recorder::recordImu(const Imu& imu) {
  if (!accept(DataType::kImu)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeImu(imu, ros2::frameFor(DataType::kImu, config_.frames), scratch_);
    writeMessage(DataType::kImu, imu.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(DataType::kImu, imu.stamp,
              format("w=(%.5f %.5f %.5f) a=(%.5f %.5f %.5f)", imu.angular_velocity.x,
                     imu.angular_velocity.y, imu.angular_velocity.z, imu.linear_acceleration.x,
                     imu.linear_acceleration.y, imu.linear_acceleration.z));
  }
}

void Recorder::recordNavSatFix(const NavSatFix& fix) {
  if (!accept(fix.source)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeNavSatFix(fix, ros2::frameFor(fix.source, config_.frames), scratch_);
    writeMessage(fix.source, fix.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(fix.source, fix.stamp,
              format("lat=%.7f lon=%.7f alt=%.3f status=%d service=%s cov_type=%u", fix.latitude,
                     fix.longitude, fix.altitude, static_cast<int>(fix.status),
                     gnssServiceToString(fix.service).c_str(),
                     static_cast<unsigned>(fix.position_covariance_type)));
  }
}

void Recorder::recordGga(const GgaSentence& gga) {
  if (!accept(DataType::kGga)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeGga(gga, ros2::frameFor(DataType::kGga, config_.frames), scratch_);
    writeMessage(DataType::kGga, gga.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(DataType::kGga, gga.stamp,
              format("id=%s utc=%.3f lat=%.7f%s lon=%.7f%s qual=%u sats=%u hdop=%.2f alt=%.3f%s "
                     "undulation=%.3f%s diff_age=%u station=%s",
                     gga.message_id.c_str(), gga.utc_second, gga.latitude,
                     printableChar(gga.latitude_direction).c_str(), gga.longitude,
                     printableChar(gga.longitude_direction).c_str(),
                     static_cast<unsigned>(gga.position_status),
                     static_cast<unsigned>(gga.num_satellites), static_cast<double>(gga.hdop),
                     static_cast<double>(gga.altitude),
                     printableChar(gga.altitude_units).c_str(),
                     static_cast<double>(gga.undulation),
                     printableChar(gga.undulation_units).c_str(),
                     static_cast<unsigned>(gga.diff_age), gga.station_id.c_str()));
  }
}

void Recorder::recordRmc(const RmcSentence& rmc) {
  if (!accept(DataType::kRmc)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeRmc(rmc, ros2::frameFor(DataType::kRmc, config_.frames), scratch_);
    writeMessage(DataType::kRmc, rmc.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(DataType::kRmc, rmc.stamp,
              format("id=%s utc=%.3f lat=%.7f%s lon=%.7f%s speed=%.3fkn track=%.2f date=%s "
                     "mag_var=%.3f%s mode=%s",
                     rmc.message_id.c_str(), rmc.utc_second, rmc.latitude,
                     printableChar(rmc.latitude_direction).c_str(), rmc.longitude,
                     printableChar(rmc.longitude_direction).c_str(), rmc.speed, rmc.track,
                     rmc.date.c_str(), rmc.magnetic_variation,
                     printableChar(rmc.magnetic_variation_direction).c_str(),
                     printableChar(rmc.mode).c_str()));
  }
}

void Recorder::recordZda(const ZdaSentence& zda) {
  if (!accept(DataType::kZda)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeZda(zda, ros2::frameFor(DataType::kZda, config_.frames), scratch_);
    writeMessage(DataType::kZda, zda.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(DataType::kZda, zda.stamp,
              format("id=%s utc=%u date=%04u-%02u-%02u tz=%+d:%02u", zda.message_id.c_str(),
                     zda.utc_second, static_cast<unsigned>(zda.year),
                     static_cast<unsigned>(zda.month), static_cast<unsigned>(zda.day),
                     static_cast<int>(zda.hour_offset_gmt),
                     static_cast<unsigned>(zda.minute_offset_gmt)));
  }
}

void Recorder::recordText(const TextStatus& status) {
  if (!accept(status.source)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeString(status.text, scratch_);
    writeMessage(status.source, status.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(status.source, status.stamp, format("\"%s\"", status.text.c_str()));
  }
}

void Recorder::recordDiagnostics(const Diagnostics& diagnostics) {
  if (!accept(DataType::kDiagnosticsArray)) {
    return;
  }
  if (config_.mcap) {
    ros2::encodeDiagnostics(diagnostics, config_.diagnostic_status_name, scratch_);
    writeMessage(DataType::kDiagnosticsArray, diagnostics.stamp, scratch_);
  }
  if (text_file_ != nullptr) {
    writeText(DataType::kDiagnosticsArray, diagnostics.stamp,
              format("v%s %s %s temp=%uC cpu=%u%% uptime=%llus odom=%s/%s gnss=%s/%s",
                     diagnostics.softwareVersion().c_str(), diagnostics.device_id.c_str(),
                     diagnostics.healthy() ? "healthy" : "FAULT",
                     static_cast<unsigned>(diagnostics.device_temperature),
                     static_cast<unsigned>(diagnostics.cpu_usage),
                     static_cast<unsigned long long>(diagnostics.elapsed_time),
                     toString(diagnostics.odometryState()),
                     toString(diagnostics.odometrySource().kind), toString(diagnostics.gnssState()),
                     toString(diagnostics.gnssSource().kind)));
  }
}

// ******************** Callback wiring ********************

void Recorder::attach(ClientCallbacks& callbacks) {
  Recorder* const self = this;

  // Each wrapper keeps the callback that was already installed and calls it
  // first, so that a display keeps working while the recording runs.
  {
    auto previous = callbacks.on_odometry;
    callbacks.on_odometry = [self, previous](const Odometry& odometry) {
      if (previous) {
        previous(odometry);
      }
      self->recordOdometry(odometry);
    };
  }
  {
    auto previous = callbacks.on_point_cloud;
    callbacks.on_point_cloud = [self, previous](const PointCloud& cloud) {
      if (previous) {
        previous(cloud);
      }
      self->recordPointCloud(cloud);
    };
  }
  {
    auto previous = callbacks.on_imu;
    callbacks.on_imu = [self, previous](const Imu& imu) {
      if (previous) {
        previous(imu);
      }
      self->recordImu(imu);
    };
  }
  {
    auto previous = callbacks.on_nav_sat_fix;
    callbacks.on_nav_sat_fix = [self, previous](const NavSatFix& fix) {
      if (previous) {
        previous(fix);
      }
      self->recordNavSatFix(fix);
    };
  }
  {
    auto previous = callbacks.on_gga;
    callbacks.on_gga = [self, previous](const GgaSentence& gga) {
      if (previous) {
        previous(gga);
      }
      self->recordGga(gga);
    };
  }
  {
    auto previous = callbacks.on_rmc;
    callbacks.on_rmc = [self, previous](const RmcSentence& rmc) {
      if (previous) {
        previous(rmc);
      }
      self->recordRmc(rmc);
    };
  }
  {
    auto previous = callbacks.on_zda;
    callbacks.on_zda = [self, previous](const ZdaSentence& zda) {
      if (previous) {
        previous(zda);
      }
      self->recordZda(zda);
    };
  }
  {
    auto previous = callbacks.on_stability;
    callbacks.on_stability = [self, previous](const TextStatus& status, StabilityState state) {
      if (previous) {
        previous(status, state);
      }
      self->recordText(status);
    };
  }
  {
    auto previous = callbacks.on_source;
    callbacks.on_source = [self, previous](const TextStatus& status, const SourceInfo& info) {
      if (previous) {
        previous(status, info);
      }
      self->recordText(status);
    };
  }
  {
    auto previous = callbacks.on_diagnostics;
    callbacks.on_diagnostics = [self, previous](const Diagnostics& diagnostics) {
      if (previous) {
        previous(diagnostics);
      }
      self->recordDiagnostics(diagnostics);
    };
  }
}

// ******************** rosbag2 metadata ********************

bool Recorder::writeMetadata() {
  if (!config_.mcap || mcap_path_.empty()) {
    return true;
  }

  const std::string path = join(directory_, "metadata.yaml");
  std::FILE* file = std::fopen(path.c_str(), "wb");
  if (file == nullptr) {
    return false;
  }

  const std::string relative = bag_name_ + "_0.mcap";
  const std::uint64_t start = first_log_time_;
  const std::uint64_t duration = last_log_time_ > first_log_time_ ? last_log_time_ - first_log_time_
                                                                  : 0;
  const bool jazzy = config_.distro == RosDistro::kJazzy;

  std::fprintf(file, "rosbag2_bagfile_information:\n");
  std::fprintf(file, "  version: %d\n", jazzy ? 9 : 5);
  std::fprintf(file, "  storage_identifier: mcap\n");
  std::fprintf(file, "  relative_file_paths:\n    - %s\n", relative.c_str());
  std::fprintf(file, "  duration:\n    nanoseconds: %llu\n",
               static_cast<unsigned long long>(duration));
  std::fprintf(file, "  starting_time:\n    nanoseconds_since_epoch: %llu\n",
               static_cast<unsigned long long>(start));
  std::fprintf(file, "  message_count: %llu\n",
               static_cast<unsigned long long>(stats_.total_recorded));

  std::fprintf(file, "  topics_with_message_count:\n");
  for (unsigned i = kMinDataType; i <= kMaxDataType; ++i) {
    if (stats_.recorded[i] == 0) {
      continue;
    }
    const DataType type = static_cast<DataType>(i);
    const RecordRule& rule = config_.rules[i];
    const std::string topic = rule.topic.empty() ? ros2::defaultTopic(type) : rule.topic;

    std::fprintf(file, "    - topic_metadata:\n");
    std::fprintf(file, "        name: %s\n", topic.c_str());
    std::fprintf(file, "        type: %s\n", ros2::typeName(type));
    std::fprintf(file, "        serialization_format: cdr\n");
    if (jazzy) {
      // From Iron onwards the profiles are a sequence and each topic carries a
      // type description hash. An empty hash makes the reader fall back to the
      // message package, which is what a bag recorded elsewhere needs anyway.
      std::fprintf(file, "        offered_qos_profiles: []\n");
      std::fprintf(file, "        type_description_hash: \"\"\n");
    } else {
      std::fprintf(file, "        offered_qos_profiles: \"\"\n");
    }
    std::fprintf(file, "      message_count: %llu\n",
                 static_cast<unsigned long long>(stats_.recorded[i]));
  }

  std::fprintf(file, "  compression_format: \"\"\n");
  std::fprintf(file, "  compression_mode: \"\"\n");
  std::fprintf(file, "  files:\n");
  std::fprintf(file, "    - path: %s\n", relative.c_str());
  std::fprintf(file, "      starting_time:\n        nanoseconds_since_epoch: %llu\n",
               static_cast<unsigned long long>(start));
  std::fprintf(file, "      duration:\n        nanoseconds: %llu\n",
               static_cast<unsigned long long>(duration));
  std::fprintf(file, "      message_count: %llu\n",
               static_cast<unsigned long long>(stats_.total_recorded));

  if (jazzy) {
    std::fprintf(file, "  custom_data: {}\n");
    std::fprintf(file, "  ros_distro: %s\n", toString(config_.distro));
  }

  std::fclose(file);
  return true;
}

}  // namespace rsf
