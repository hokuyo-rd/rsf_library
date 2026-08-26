// rsf_recorder - records what the sensor sends, as a text log and a ROS 2 bag.
//
// SPDX-License-Identifier: Apache-2.0
//
// The standalone half of the recorder. It connects like rsf_driver does, but
// instead of displaying the stream it writes it out under the rules of a
// configuration file:
//
//   rsf_recorder [--config record.yaml] [--host 192.168.0.100] [--port 10940]
//                [--layout auto|spec|legacy] [--output-dir DIR] [--name NAME]
//                [--duration 5m] [--formats text,mcap] [--distro humble|jazzy]
//                [--write-config PATH] [--quiet]
//
// With no configuration file the built-in defaults record every data type to
// both formats. `--write-config PATH` writes those defaults out as a commented
// file to edit.
//
// The same recorder runs inside rsf_driver as `--record CONFIG`, so a
// configuration written for one works with the other.

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "rsf/recorder.hpp"
#include "rsf/rsf.hpp"

namespace {

std::atomic<bool> g_stop{false};

void handleSignal(int) {
  g_stop.store(true);
}

struct Options {
  std::string config_path;
  std::string write_config_path;
  std::string host = rsf::kDefaultHost;
  std::uint16_t port = rsf::kDefaultPort;
  std::string layout = "auto";
  // Overrides applied on top of the configuration file, so that one file can
  // serve several runs.
  std::string output_dir;
  std::string name;
  std::string formats;
  std::string distro;
  double duration = -1.0;
  // -1 leaves the configuration alone, 0 and 1 override it.
  int chunked = -1;
  bool start_rsf = true;
  bool quiet = false;
  bool help = false;
};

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
      "  --config PATH        recording configuration (see config/recorder.yaml)\n"
      "  --write-config PATH  write the default configuration to PATH and exit\n"
      "  --host ADDRESS       sensor address (default %s)\n"
      "  --port PORT          sensor port (default %u)\n"
      "  --layout MODE        auto (default), spec, or legacy wire dialect\n"
      "  --output-dir DIR     override the output directory\n"
      "  --name NAME          override the run name (strftime patterns allowed)\n"
      "  --formats LIST       override the formats, e.g. text or mcap or text,mcap\n"
      "  --distro NAME        metadata.yaml flavour: humble or jazzy\n"
      "  --duration SPEC      stop after 3600, 90s, 30m, 8h ...\n"
      "  --no-chunks          write the mcap without a message index, so that a\n"
      "                       recording killed outright loses nothing\n"
      "  --no-rsf             record sensor data only, without position estimation\n"
      "  --quiet              only print the final summary\n"
      "  --help               show this message\n",
      program, rsf::kDefaultHost, static_cast<unsigned>(rsf::kDefaultPort));
}

bool parseArguments(int argc, char** argv, Options& options) {
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    const bool has_value = (i + 1) < argc;

    if (argument == "--help" || argument == "-h") {
      options.help = true;
      return true;
    } else if (argument == "--config" && has_value) {
      options.config_path = argv[++i];
    } else if (argument == "--write-config" && has_value) {
      options.write_config_path = argv[++i];
    } else if (argument == "--host" && has_value) {
      options.host = argv[++i];
    } else if (argument == "--port" && has_value) {
      options.port = static_cast<std::uint16_t>(std::atoi(argv[++i]));
    } else if (argument == "--layout" && has_value) {
      options.layout = argv[++i];
    } else if (argument == "--output-dir" && has_value) {
      options.output_dir = argv[++i];
    } else if (argument == "--name" && has_value) {
      options.name = argv[++i];
    } else if (argument == "--formats" && has_value) {
      options.formats = argv[++i];
    } else if (argument == "--distro" && has_value) {
      options.distro = argv[++i];
    } else if (argument == "--duration" && has_value) {
      if (!parseDuration(argv[++i], options.duration)) {
        std::fprintf(stderr, "unrecognised --duration value: %s\n", argv[i]);
        return false;
      }
    } else if (argument == "--no-chunks") {
      options.chunked = 0;
    } else if (argument == "--no-rsf") {
      options.start_rsf = false;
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

// The command line wins over the file, so that one configuration can be reused
// with a different destination or length.
bool applyOverrides(const Options& options, rsf::RecorderConfig& config, std::string& error) {
  if (!options.output_dir.empty()) {
    config.output_dir = options.output_dir;
  }
  if (!options.name.empty()) {
    config.name = options.name;
  }
  if (options.duration >= 0.0) {
    config.duration = options.duration;
  }
  if (options.chunked >= 0) {
    config.chunked = options.chunked != 0;
  }
  if (!options.distro.empty() && !rsf::parseRosDistro(options.distro, config.distro)) {
    error = "unknown --distro value: " + options.distro;
    return false;
  }
  if (!options.formats.empty()) {
    config.text = false;
    config.mcap = false;
    std::string current;
    std::string list = options.formats + ",";
    for (const char c : list) {
      if (c != ',') {
        current.push_back(c);
        continue;
      }
      if (current == "text" || current == "txt" || current == "log") {
        config.text = true;
      } else if (current == "mcap" || current == "bag") {
        config.mcap = true;
      } else if (!current.empty()) {
        error = "unknown format: " + current;
        return false;
      }
      current.clear();
    }
    if (!config.text && !config.mcap) {
      error = "--formats selected nothing to write";
      return false;
    }
  }
  return true;
}

void printSummary(const rsf::Recorder& recorder) {
  const rsf::RecorderStats& stats = recorder.stats();

  std::printf("\n==== recording ====\n");
  std::printf("  directory  %s\n", recorder.directory().c_str());
  if (!recorder.mcapPath().empty()) {
    std::printf("  bag        %s (%.2f MB)\n", recorder.mcapPath().c_str(),
                static_cast<double>(stats.bytes_mcap) / 1e6);
  }
  if (!recorder.textPath().empty()) {
    std::printf("  text log   %s (%.2f MB)\n", recorder.textPath().c_str(),
                static_cast<double>(stats.bytes_text) / 1e6);
  }
  std::printf("  recorded   %" PRIu64 " of %" PRIu64 " messages in %.1f s\n\n",
              stats.total_recorded, stats.total_seen, recorder.elapsed());

  std::printf("  %-18s %12s %12s  %s\n", "DATA TYPE", "RECORDED", "RECEIVED", "TOPIC");
  for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
    if (stats.seen[i] == 0 && stats.recorded[i] == 0) {
      continue;
    }
    const rsf::DataType type = static_cast<rsf::DataType>(i);
    const rsf::RecordRule& rule = recorder.config().rules[i];
    const std::string topic =
        rule.topic.empty() ? rsf::ros2::defaultTopic(type) : rule.topic;
    std::printf("  %-18s %12" PRIu64 " %12" PRIu64 "  %s\n", rsf::toString(type), stats.recorded[i],
                stats.seen[i], stats.recorded[i] > 0 ? topic.c_str() : "-");
  }
  std::fflush(stdout);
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

  if (!options.write_config_path.empty()) {
    const std::string text = rsf::defaultRecorderConfigText();
    std::FILE* file = std::fopen(options.write_config_path.c_str(), "wb");
    if (file == nullptr) {
      std::fprintf(stderr, "could not write %s\n", options.write_config_path.c_str());
      return 1;
    }
    std::fwrite(text.data(), 1, text.size(), file);
    std::fclose(file);
    std::printf("wrote %s\n", options.write_config_path.c_str());
    return 0;
  }

  rsf::RecorderConfig record_config;
  if (!options.config_path.empty()) {
    std::string error;
    if (!rsf::loadRecorderConfig(options.config_path, record_config, error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 2;
    }
  }
  {
    std::string error;
    if (!applyOverrides(options, record_config, error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 2;
    }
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
    return 2;
  }

  rsf::Recorder recorder(record_config);
  {
    std::string error;
    if (!recorder.open(error)) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 1;
    }
  }

  rsf::Client client(config);
  rsf::ClientCallbacks callbacks;
  if (!options.quiet) {
    callbacks.on_connection_state = [](rsf::ConnectionState state) {
      std::printf("[state] %s\n", rsf::toString(state));
      std::fflush(stdout);
    };
    callbacks.on_log = [](rsf::LogLevel level, const std::string& message) {
      if (level == rsf::LogLevel::kWarn || level == rsf::LogLevel::kError) {
        std::printf("[%s] %s\n", rsf::toString(level), message.c_str());
        std::fflush(stdout);
      }
    };
  }
  recorder.attach(callbacks);
  client.setCallbacks(callbacks);

  if (!options.quiet) {
    std::printf("rsf_recorder %s - %s:%u -> %s\n", rsf::versionString(), options.host.c_str(),
                static_cast<unsigned>(options.port), recorder.directory().c_str());
    std::fflush(stdout);
  }

  auto last_report = std::chrono::steady_clock::now();
  std::uint64_t recorded_at_report = 0;

  while (!g_stop.load() && !recorder.finished()) {
    if (!client.spinOnce(std::chrono::milliseconds(200))) {
      break;
    }

    const auto now = std::chrono::steady_clock::now();
    const double since_report = std::chrono::duration<double>(now - last_report).count();
    if (!options.quiet && since_report >= 1.0) {
      const rsf::RecorderStats& stats = recorder.stats();
      std::printf("\r[%8.1f s] %" PRIu64 " msgs (%.0f/s)  %.2f MB bag  %.2f MB text   ",
                  recorder.elapsed(), stats.total_recorded,
                  static_cast<double>(stats.total_recorded - recorded_at_report) / since_report,
                  static_cast<double>(stats.bytes_mcap) / 1e6,
                  static_cast<double>(stats.bytes_text) / 1e6);
      std::fflush(stdout);
      recorded_at_report = stats.total_recorded;
      last_report = now;
    }
  }

  client.disconnect();
  recorder.close();
  printSummary(recorder);
  return 0;
}
