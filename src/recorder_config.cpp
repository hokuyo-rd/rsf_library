// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0
//
// Reading of the recorder configuration file.
//
// The format is a deliberately small subset of YAML, chosen so that the file
// looks like the ROS 2 parameter files next to it while the parser stays a few
// hundred lines with no dependency:
//
//   * comments start with '#', outside quotes;
//   * top level keys introduce a section, one of recorder / frames / defaults
//     / data;
//   * inside a section, `key: value` pairs indented by two spaces;
//   * `data:` holds a list whose items start with `- key: value` and continue
//     with further indented `key: value` lines;
//   * an inline list is written `[a, b]`;
//   * values may be quoted, and durations may carry an s / m / h suffix.
//
// Anything outside that subset is reported with its line number rather than
// being quietly ignored, so a typo in a recording configuration is not
// discovered after the run.

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "rsf/recorder.hpp"

namespace rsf {
namespace {

std::string trim(const std::string& text) {
  std::size_t begin = 0;
  std::size_t end = text.size();
  while (begin < end && std::isspace(static_cast<unsigned char>(text[begin])) != 0) {
    ++begin;
  }
  while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1])) != 0) {
    --end;
  }
  return text.substr(begin, end - begin);
}

std::string toLower(const std::string& text) {
  std::string lower = text;
  for (char& c : lower) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return lower;
}

// Removes an unquoted trailing comment and the surrounding quotes of a value.
std::string cleanValue(const std::string& raw) {
  std::string value;
  bool in_single = false;
  bool in_double = false;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const char c = raw[i];
    if (c == '\'' && !in_double) {
      in_single = !in_single;
      continue;
    }
    if (c == '"' && !in_single) {
      in_double = !in_double;
      continue;
    }
    if (c == '#' && !in_single && !in_double) {
      break;
    }
    value.push_back(c);
  }
  return trim(value);
}

bool parseBool(const std::string& text, bool& value) {
  const std::string lower = toLower(text);
  if (lower == "true" || lower == "yes" || lower == "on" || lower == "1") {
    value = true;
    return true;
  }
  if (lower == "false" || lower == "no" || lower == "off" || lower == "0") {
    value = false;
    return true;
  }
  return false;
}

// Seconds, accepting a bare number or one of the 90s / 5m / 2h forms.
bool parseSeconds(const std::string& text, double& seconds) {
  if (text.empty()) {
    return false;
  }
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || value < 0.0) {
    return false;
  }
  std::string suffix = trim(std::string(end));
  if (suffix.empty()) {
    seconds = value;
    return true;
  }
  if (suffix.size() != 1) {
    return false;
  }
  switch (std::tolower(static_cast<unsigned char>(suffix[0]))) {
    case 's': seconds = value; return true;
    case 'm': seconds = value * 60.0; return true;
    case 'h': seconds = value * 3600.0; return true;
    case 'd': seconds = value * 86400.0; return true;
    default: return false;
  }
}

bool parseUnsigned(const std::string& text, std::uint64_t& value) {
  if (text.empty()) {
    return false;
  }
  char* end = nullptr;
  const long long parsed = std::strtoll(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0' || parsed < 0) {
    return false;
  }
  value = static_cast<std::uint64_t>(parsed);
  return true;
}

bool parseDouble(const std::string& text, double& value) {
  char* end = nullptr;
  const double parsed = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || parsed < 0.0) {
    return false;
  }
  value = parsed;
  return true;
}

// "[a, b]" or a bare "a" become a list of items.
std::vector<std::string> parseList(const std::string& text) {
  std::string body = trim(text);
  if (body.size() >= 2 && body.front() == '[' && body.back() == ']') {
    body = body.substr(1, body.size() - 2);
  }
  std::vector<std::string> items;
  std::string current;
  for (const char c : body) {
    if (c == ',') {
      const std::string item = trim(current);
      if (!item.empty()) {
        items.push_back(item);
      }
      current.clear();
      continue;
    }
    current.push_back(c);
  }
  const std::string item = trim(current);
  if (!item.empty()) {
    items.push_back(item);
  }
  return items;
}

std::string errorAt(std::size_t line, const std::string& message) {
  return "line " + std::to_string(line) + ": " + message;
}

// ******************** Rule keys ********************

bool applyRuleKey(RecordRule& rule, const std::string& key, const std::string& value,
                  std::string& reason) {
  if (key == "enabled") {
    if (!parseBool(value, rule.enabled)) {
      reason = "enabled expects true or false";
      return false;
    }
    return true;
  }
  if (key == "topic") {
    rule.topic = value;
    return true;
  }
  if (key == "decimate") {
    std::uint64_t parsed = 0;
    if (!parseUnsigned(value, parsed) || parsed == 0) {
      reason = "decimate expects a positive whole number";
      return false;
    }
    rule.decimate = static_cast<unsigned>(parsed);
    return true;
  }
  if (key == "max_rate") {
    if (!parseDouble(value, rule.max_rate)) {
      reason = "max_rate expects a number in Hz";
      return false;
    }
    return true;
  }
  if (key == "max_messages") {
    if (!parseUnsigned(value, rule.max_messages)) {
      reason = "max_messages expects a whole number";
      return false;
    }
    return true;
  }
  if (key == "duration") {
    if (!parseSeconds(value, rule.duration)) {
      reason = "duration expects seconds, or a value such as 30s / 5m / 1h";
      return false;
    }
    return true;
  }
  if (key == "start_delay") {
    if (!parseSeconds(value, rule.start_delay)) {
      reason = "start_delay expects seconds, or a value such as 30s / 5m";
      return false;
    }
    return true;
  }
  reason = "unknown key \"" + key + "\" for a data entry";
  return false;
}

}  // namespace

// ******************** Enumerations ********************

const char* toString(RosDistro distro) {
  switch (distro) {
    case RosDistro::kHumble:
      return "humble";
    case RosDistro::kJazzy:
      return "jazzy";
  }
  return "unknown";
}

bool parseRosDistro(const std::string& text, RosDistro& distro) {
  const std::string lower = toLower(trim(text));
  if (lower == "humble") {
    distro = RosDistro::kHumble;
    return true;
  }
  if (lower == "jazzy" || lower == "iron" || lower == "rolling") {
    // Iron and Rolling read the same metadata layout as Jazzy.
    distro = RosDistro::kJazzy;
    return true;
  }
  return false;
}

bool parseDataType(const std::string& text, DataType& type) {
  const std::string lower = toLower(trim(text));
  if (lower.empty()) {
    return false;
  }
  for (unsigned i = kMinDataType; i <= kMaxDataType; ++i) {
    const DataType candidate = static_cast<DataType>(i);
    if (lower == toLower(toString(candidate))) {
      type = candidate;
      return true;
    }
  }
  // Short names for the types that are asked for most often.
  if (lower == "cloud" || lower == "point_cloud" || lower == "pointcloud") {
    type = DataType::kHokuyoCloud2;
    return true;
  }
  if (lower == "diagnostics") {
    type = DataType::kDiagnosticsArray;
    return true;
  }
  if (lower == "fix" || lower == "nav_sat_fix") {
    type = DataType::kFix;
    return true;
  }
  return false;
}

// ******************** Parsing ********************

bool parseRecorderConfig(const std::string& text, RecorderConfig& config, std::string& error) {
  RecorderConfig parsed;  // defaults, overwritten as the file is read

  std::vector<std::pair<std::string, std::string>> default_keys;
  std::vector<std::pair<DataType, std::vector<std::pair<std::string, std::string>>>> entries;

  std::string section;
  std::size_t line_number = 0;
  std::size_t item_indent = 0;
  bool in_item = false;

  std::size_t position = 0;
  while (position <= text.size()) {
    const std::size_t newline = text.find('\n', position);
    std::string raw_line =
        text.substr(position, newline == std::string::npos ? std::string::npos : newline - position);
    position = newline == std::string::npos ? text.size() + 1 : newline + 1;
    ++line_number;

    // A file saved with CRLF endings reads the same as one with LF: without
    // this, every blank line would still hold a lone carriage return and be
    // rejected as a malformed "key: value" pair.
    while (!raw_line.empty() && raw_line.back() == '\r') {
      raw_line.pop_back();
    }

    if (raw_line.find('\t') != std::string::npos) {
      error = errorAt(line_number, "tabs are not allowed for indentation");
      return false;
    }
    const std::size_t indent = raw_line.find_first_not_of(' ');
    if (indent == std::string::npos) {
      continue;  // blank
    }
    std::string line = raw_line.substr(indent);
    if (line.empty() || line[0] == '#') {
      continue;
    }

    // A list item inside data:, which may carry its first key on the same line.
    bool starts_item = false;
    if (line[0] == '-') {
      starts_item = true;
      line = trim(line.substr(1));
    }

    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
      error = errorAt(line_number, "expected \"key: value\"");
      return false;
    }
    const std::string key = trim(line.substr(0, colon));
    const std::string value = cleanValue(line.substr(colon + 1));

    if (key.empty()) {
      error = errorAt(line_number, "empty key");
      return false;
    }

    // Top level: a key with no value opens a section.
    if (indent == 0 && !starts_item) {
      if (!value.empty()) {
        error = errorAt(line_number, "\"" + key + "\" is a section and takes no value");
        return false;
      }
      if (key != "recorder" && key != "frames" && key != "defaults" && key != "data") {
        error = errorAt(line_number, "unknown section \"" + key + "\"");
        return false;
      }
      section = key;
      in_item = false;
      continue;
    }

    if (section.empty()) {
      error = errorAt(line_number, "\"" + key + "\" is outside any section");
      return false;
    }

    if (section == "data") {
      if (starts_item) {
        DataType type = DataType::kImu;
        if (key != "type") {
          error = errorAt(line_number, "a data entry has to start with \"- type: ...\"");
          return false;
        }
        if (!parseDataType(value, type)) {
          error = errorAt(line_number, "unknown data type \"" + value + "\"");
          return false;
        }
        entries.push_back({type, {}});
        item_indent = indent;
        in_item = true;
        continue;
      }
      if (!in_item || indent <= item_indent) {
        error = errorAt(line_number, "\"" + key + "\" is not inside a data entry");
        return false;
      }
      if (key == "type") {
        error = errorAt(line_number, "a data entry carries one type, on its first line");
        return false;
      }
      entries.back().second.push_back({key, value});
      continue;
    }

    if (starts_item) {
      error = errorAt(line_number, "only the data section holds a list");
      return false;
    }

    if (section == "defaults") {
      default_keys.push_back({key, value});
      continue;
    }

    if (section == "frames") {
      if (key == "odom") {
        parsed.frames.odom = value;
      } else if (key == "utm") {
        parsed.frames.utm = value;
      } else if (key == "lidar") {
        parsed.frames.lidar = value;
      } else if (key == "imu") {
        parsed.frames.imu = value;
      } else if (key == "gnss") {
        parsed.frames.gnss = value;
      } else {
        error = errorAt(line_number, "unknown frame \"" + key + "\"");
        return false;
      }
      continue;
    }

    // section == "recorder"
    if (key == "output_dir") {
      parsed.output_dir = value;
    } else if (key == "name") {
      parsed.name = value;
    } else if (key == "formats") {
      parsed.text = false;
      parsed.mcap = false;
      for (const std::string& format : parseList(value)) {
        const std::string lower = toLower(format);
        if (lower == "text" || lower == "txt" || lower == "log") {
          parsed.text = true;
        } else if (lower == "mcap" || lower == "bag" || lower == "ros2") {
          parsed.mcap = true;
        } else {
          error = errorAt(line_number, "unknown format \"" + format + "\"");
          return false;
        }
      }
    } else if (key == "text") {
      if (!parseBool(value, parsed.text)) {
        error = errorAt(line_number, "text expects true or false");
        return false;
      }
    } else if (key == "mcap") {
      if (!parseBool(value, parsed.mcap)) {
        error = errorAt(line_number, "mcap expects true or false");
        return false;
      }
    } else if (key == "ros_distro") {
      if (!parseRosDistro(value, parsed.distro)) {
        error = errorAt(line_number, "ros_distro expects humble or jazzy");
        return false;
      }
    } else if (key == "chunked") {
      if (!parseBool(value, parsed.chunked)) {
        error = errorAt(line_number, "chunked expects true or false");
        return false;
      }
    } else if (key == "duration") {
      if (!parseSeconds(value, parsed.duration)) {
        error = errorAt(line_number, "duration expects seconds, or 30s / 5m / 1h");
        return false;
      }
    } else if (key == "max_messages") {
      if (!parseUnsigned(value, parsed.max_messages)) {
        error = errorAt(line_number, "max_messages expects a whole number");
        return false;
      }
    } else if (key == "max_size_mb") {
      double megabytes = 0.0;
      if (!parseDouble(value, megabytes)) {
        error = errorAt(line_number, "max_size_mb expects a number");
        return false;
      }
      parsed.max_bytes = static_cast<std::uint64_t>(megabytes * 1e6);
    } else if (key == "diagnostic_status_name") {
      parsed.diagnostic_status_name = value;
    } else {
      error = errorAt(line_number, "unknown key \"" + key + "\" in the recorder section");
      return false;
    }
  }

  // The defaults apply to every type first, then each data entry overrides
  // them for its own type. Written the other way round, a defaults block below
  // the data section would undo the entries above it.
  RecordRule defaults;
  for (const std::pair<std::string, std::string>& entry : default_keys) {
    std::string reason;
    if (entry.first == "topic") {
      error = "topic cannot be set in defaults; it belongs to one data entry";
      return false;
    }
    if (!applyRuleKey(defaults, entry.first, entry.second, reason)) {
      error = "defaults: " + reason;
      return false;
    }
  }
  for (unsigned i = kMinDataType; i <= kMaxDataType; ++i) {
    parsed.rules[i] = defaults;
  }

  for (const auto& entry : entries) {
    RecordRule& rule = parsed.rule(entry.first);
    // A type that is listed is meant to be recorded, unless it says otherwise.
    rule.enabled = true;
    for (const std::pair<std::string, std::string>& key_value : entry.second) {
      std::string reason;
      if (!applyRuleKey(rule, key_value.first, key_value.second, reason)) {
        error = std::string(toString(entry.first)) + ": " + reason;
        return false;
      }
    }
  }

  if (!parsed.text && !parsed.mcap) {
    error = "both output formats are switched off, so there is nothing to record";
    return false;
  }

  config = parsed;
  return true;
}

bool loadRecorderConfig(const std::string& path, RecorderConfig& config, std::string& error) {
  std::FILE* file = std::fopen(path.c_str(), "rb");
  if (file == nullptr) {
    error = "could not open " + path;
    return false;
  }
  std::string text;
  char buffer[4096];
  std::size_t read = 0;
  while ((read = std::fread(buffer, 1, sizeof(buffer), file)) > 0) {
    text.append(buffer, read);
  }
  std::fclose(file);

  if (!parseRecorderConfig(text, config, error)) {
    error = path + ": " + error;
    return false;
  }
  return true;
}

std::string defaultRecorderConfigText() {
  return
      "# rsf_recorder / rsf_driver --record configuration.\n"
      "#\n"
      "# Durations accept seconds or a suffixed form: 30s, 5m, 1h. A value of 0\n"
      "# anywhere means \"no limit\".\n"
      "\n"
      "recorder:\n"
      "  output_dir: \"./records\"     # where the run directory is created\n"
      "  name: \"rsf_%Y%m%d_%H%M%S\"  # strftime, so runs sort by start time\n"
      "  formats: [text, mcap]       # either or both\n"
      "  ros_distro: jazzy           # metadata.yaml flavour: humble or jazzy\n"
      "  chunked: true               # index the mcap so readers can seek by time;\n"
      "                              # false writes every message straight out instead,\n"
      "                              # which loses nothing if the recorder is killed\n"
      "  duration: 0                 # stop the whole recording after this long\n"
      "  max_messages: 0             # ... or after this many messages\n"
      "  max_size_mb: 0              # ... or once the bag reaches this size\n"
      "  diagnostic_status_name: rsf_device\n"
      "\n"
      "# frame_id values written into the message headers. The defaults match\n"
      "# config/rsf_node2.yaml of the ROS 2 package.\n"
      "frames:\n"
      "  odom: rsf_odom\n"
      "  utm: rsf_utm/utm\n"
      "  lidar: rsf_hokuyo3d\n"
      "  imu: rsf_hokuyo3d_imu\n"
      "  gnss: rsf_gnss\n"
      "\n"
      "# Applied to every data type, before the entries below.\n"
      "defaults:\n"
      "  enabled: true\n"
      "  decimate: 1                 # keep one message in N\n"
      "  max_rate: 0                 # Hz ceiling, applied after decimate\n"
      "  max_messages: 0\n"
      "  duration: 0\n"
      "  start_delay: 0\n"
      "\n"
      "# Per type settings. A type listed here is recorded even when defaults\n"
      "# switch everything off, which is the way to record a few streams only.\n"
      "#\n"
      "# Types: FIX, GGA, RMC, ZDA, HOKUYO_CLOUD2, IMU, LIO_ODOM, SWITCH_FIX,\n"
      "#        UTM_ODOM, SWITCH_ODOM, SWITCH_ODOM_STATE, SWITCH_ODOM_TYPE,\n"
      "#        SWITCH_FIX_STATE, SWITCH_FIX_TYPE, DIAGNOSTICS_ARRAY\n"
      "data:\n"
      "  - type: HOKUYO_CLOUD2\n"
      "    topic: /rsf/hokuyo_cloud2\n"
      "  - type: IMU\n"
      "    max_rate: 50              # 1 kHz on the wire, 50 Hz in the bag\n"
      "  - type: SWITCH_ODOM\n"
      "    max_rate: 100\n"
      "  - type: FIX\n"
      "  - type: DIAGNOSTICS_ARRAY\n";
}

}  // namespace rsf
