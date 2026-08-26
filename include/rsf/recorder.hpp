// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
//
// SPDX-License-Identifier: Apache-2.0
//
// Recording of everything the sensor sends, as a readable text log and as a
// ROS 2 bag in MCAP format.
//
// The recorder sits on the client callbacks and writes what passes through it.
// It can be driven two ways, and both use the same configuration file:
//
//   * rsf_driver --record CONFIG, recording while the live display runs;
//   * rsf_recorder --config CONFIG, on its own with no display.
//
// What gets recorded is decided per data type: a type can be switched off,
// thinned by a count or by a rate, capped at a number of messages or at a
// duration, and started after a delay. That is what makes it practical to keep
// the 20 Hz point cloud for ten minutes while sampling the 1 kHz IMU at 50 Hz
// into the same bag.
//
// The bag is written as a directory so that ROS 2 tooling can open it:
//
//   <output_dir>/<name>/
//     <name>_0.mcap     messages, CDR encoded, one channel per topic
//     metadata.yaml     rosbag2 metadata, in the flavour of the chosen distro
//     <name>.log        the text log, when text output is enabled
//
// The MCAP file alone is enough for `mcap` tooling and Foxglove; metadata.yaml
// is what `ros2 bag info` and rosbag2_py need on Humble.

#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "rsf/client.hpp"
#include "rsf/mcap_writer.hpp"
#include "rsf/ros2_bridge.hpp"
#include "rsf/types.hpp"

namespace rsf {

// ******************** Configuration ********************

// rosbag2's metadata.yaml has changed shape across distributions; this selects
// which one to write. The MCAP file itself is identical either way.
enum class RosDistro {
  kHumble,  // metadata version 5
  kJazzy,   // metadata version 9, with per topic type hashes and ros_distro
};

const char* toString(RosDistro distro);
bool parseRosDistro(const std::string& text, RosDistro& distro);

// Accepts "IMU", "imu", "HOKUYO_CLOUD2", "hokuyo_cloud2" and the aliases
// "cloud" / "point_cloud" / "diagnostics".
bool parseDataType(const std::string& text, DataType& type);

// What to do with one data type.
struct RecordRule {
  bool enabled = true;
  // Empty means the topic of the ROS 2 node, ros2::defaultTopic().
  std::string topic;
  // Keep one message in N. 1 records every message.
  unsigned decimate = 1;
  // Upper bound on the recorded rate in Hz, applied after decimation. 0 is no
  // limit. Useful for the 1 kHz streams, where "every 20th message" and "50 Hz"
  // mean the same thing but only one of them survives a rate change.
  double max_rate = 0.0;
  // Stop after this many recorded messages of this type. 0 is no limit.
  std::uint64_t max_messages = 0;
  // Record for this long, counted from the first message of this type that
  // passes the delay. 0 is no limit.
  double duration = 0.0;
  // Ignore this type for the first seconds of the run.
  double start_delay = 0.0;
};

struct RecorderConfig {
  // Output selection. Either can be turned off; turning both off records
  // nothing, which open() reports as an error.
  bool text = true;
  bool mcap = true;

  std::string output_dir = ".";
  // Passed through strftime, so the default names a run by its start time.
  std::string name = "rsf_%Y%m%d_%H%M%S";

  RosDistro distro = RosDistro::kJazzy;

  // Chunked MCAP carries a message index, which is what lets rosbag2 read a
  // bag in receive timestamp order, Foxglove scrub it, and `ros2 bag play
  // --start-offset` seek. Turn it off to get the older unchunked layout, where
  // every message reaches the file immediately and a recording that is killed
  // outright loses nothing.
  bool chunked = true;

  // Limits over the whole recording; 0 means no limit.
  double duration = 0.0;
  std::uint64_t max_messages = 0;
  std::uint64_t max_bytes = 0;

  // Written into the DiagnosticStatus name field, as the ROS 2 node does.
  std::string diagnostic_status_name = "rsf_device";

  ros2::FrameIds frames;

  // Indexed by DataType; entry 0 is unused.
  RecordRule rules[kMaxDataType + 1];

  RecordRule& rule(DataType type) { return rules[static_cast<unsigned>(type)]; }
  const RecordRule& rule(DataType type) const { return rules[static_cast<unsigned>(type)]; }
};

// Reads a configuration file. The format is a small YAML subset, documented in
// config/recorder.yaml. Returns false and fills `error` with the line number
// and reason when something does not parse.
bool loadRecorderConfig(const std::string& path, RecorderConfig& config, std::string& error);

// Same, from text already in memory. Used by the tests and by --config -.
bool parseRecorderConfig(const std::string& text, RecorderConfig& config, std::string& error);

// A complete, commented configuration equal to the defaults. `rsf_recorder
// --write-config PATH` writes this out as a starting point.
std::string defaultRecorderConfigText();

// ******************** Statistics ********************

struct RecorderStats {
  // Messages that reached the recorder, and those that passed the rules.
  std::uint64_t seen[kMaxDataType + 1] = {};
  std::uint64_t recorded[kMaxDataType + 1] = {};
  std::uint64_t total_seen = 0;
  std::uint64_t total_recorded = 0;
  std::uint64_t bytes_mcap = 0;
  std::uint64_t bytes_text = 0;
  // True once every enabled rule has hit a limit, or a global limit has.
  bool finished = false;
};

// ******************** Recorder ********************

class Recorder {
 public:
  explicit Recorder(const RecorderConfig& config);
  ~Recorder();

  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;

  // Creates the output directory and opens the files.
  bool open(std::string& error);
  bool isOpen() const { return open_; }
  // Writes the summary section and metadata.yaml. Called by the destructor.
  void close();

  // True once nothing further will be recorded, so a caller can stop early.
  bool finished() const { return stats_.finished; }

  void recordOdometry(const Odometry& odometry);
  void recordPointCloud(const PointCloud& cloud);
  void recordImu(const Imu& imu);
  void recordNavSatFix(const NavSatFix& fix);
  void recordGga(const GgaSentence& gga);
  void recordRmc(const RmcSentence& rmc);
  void recordZda(const ZdaSentence& zda);
  void recordText(const TextStatus& status);
  void recordDiagnostics(const Diagnostics& diagnostics);

  // Installs the recorder into a callback set, keeping whatever was already
  // there: the previous callback runs first, then the recorder. This is what
  // lets rsf_driver record and display at the same time.
  void attach(ClientCallbacks& callbacks);

  const RecorderStats& stats() const { return stats_; }
  const RecorderConfig& config() const { return config_; }
  // Directory holding the bag, the text log and metadata.yaml.
  const std::string& directory() const { return directory_; }
  const std::string& mcapPath() const { return mcap_path_; }
  const std::string& textPath() const { return text_path_; }
  // Elapsed seconds since open().
  double elapsed() const;

 private:
  struct RuleState {
    std::uint64_t seen = 0;
    std::uint64_t recorded = 0;
    bool started = false;
    bool done = false;
    std::chrono::steady_clock::time_point first;
    std::chrono::steady_clock::time_point last_recorded;
    std::uint16_t channel = 0;
    std::uint32_t sequence = 0;
  };

  // Decides whether this message passes the rules, and books it in if so.
  bool accept(DataType type);
  void writeMessage(DataType type, const Timestamp& stamp, const std::vector<std::uint8_t>& cdr);
  void writeText(DataType type, const Timestamp& stamp, const std::string& line);
  void updateFinished();
  bool ensureChannel(DataType type);
  bool writeMetadata();

  RecorderConfig config_;
  RecorderStats stats_;
  RuleState states_[kMaxDataType + 1];

  bool open_ = false;
  std::string directory_;
  std::string mcap_path_;
  std::string text_path_;
  std::string bag_name_;

  McapWriter mcap_;
  std::FILE* text_file_ = nullptr;
  std::vector<std::uint8_t> scratch_;

  std::chrono::steady_clock::time_point started_;
  std::uint64_t first_log_time_ = 0;
  std::uint64_t last_log_time_ = 0;
};

}  // namespace rsf
