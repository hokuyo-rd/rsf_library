// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/types.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>

namespace rsf {
namespace {

std::string normalize(const std::string& text) {
  // Lower cases and collapses every run of whitespace to a single space, so the
  // spacing differences inside literals such as "LIO ( gnss is abnormal )" do
  // not matter.
  std::string out;
  out.reserve(text.size());
  bool pending_space = false;
  for (char raw : text) {
    const unsigned char c = static_cast<unsigned char>(raw);
    if (std::isspace(c) || c == '\0') {
      pending_space = !out.empty();
      continue;
    }
    if (pending_space) {
      out.push_back(' ');
      pending_space = false;
    }
    out.push_back(static_cast<char>(std::tolower(c)));
  }
  return out;
}

bool contains(const std::string& haystack, const char* needle) {
  return haystack.find(needle) != std::string::npos;
}

double nmeaToDegrees(double ddmm, char direction) {
  // NMEA packs latitude as ddmm.mmmm and longitude as dddmm.mmmm.
  const double magnitude = std::fabs(ddmm);
  const double degrees = std::floor(magnitude / 100.0);
  const double minutes = magnitude - degrees * 100.0;
  double value = degrees + minutes / 60.0;
  if (direction == 'S' || direction == 's' || direction == 'W' || direction == 'w') {
    value = -value;
  } else if (ddmm < 0.0) {
    value = -value;
  }
  return value;
}

}  // namespace

// ******************** Geometry ********************

Vector3f toRollPitchYaw(const Quaternionf& q) {
  const double x = q.x;
  const double y = q.y;
  const double z = q.z;
  const double w = q.w;

  Vector3f rpy;

  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  rpy.x = static_cast<float>(std::atan2(sinr_cosp, cosr_cosp));

  double sinp = 2.0 * (w * y - z * x);
  if (sinp > 1.0) {
    sinp = 1.0;
  } else if (sinp < -1.0) {
    sinp = -1.0;
  }
  rpy.y = static_cast<float>(std::asin(sinp));

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  rpy.z = static_cast<float>(std::atan2(siny_cosp, cosy_cosp));

  return rpy;
}

Vector3f imuToLidarFrame(const Vector3f& imu_vector) {
  // Section 3.8.7: IMU (x, y, z) corresponds to LiDAR (y, z, x), so the LiDAR
  // x axis reads the IMU z component and so on.
  Vector3f out;
  out.x = imu_vector.z;
  out.y = imu_vector.x;
  out.z = imu_vector.y;
  return out;
}

// ******************** GNSS ********************

const char* toString(FixStatus status) {
  switch (status) {
    case FixStatus::kNoFix:
      return "no-fix";
    case FixStatus::kFix:
      return "fix";
    case FixStatus::kSbasFix:
      return "sbas-fix";
    case FixStatus::kGbasFix:
      return "gbas-fix";
  }
  return "unknown";
}

const char* toString(CovarianceType type) {
  switch (type) {
    case CovarianceType::kUnknown:
      return "unknown";
    case CovarianceType::kApproximated:
      return "approximated";
    case CovarianceType::kDiagonalKnown:
      return "diagonal-known";
    case CovarianceType::kKnown:
      return "known";
  }
  return "unknown";
}

std::string gnssServiceToString(std::uint16_t service) {
  if (service == 0) {
    return "none";
  }

  struct Flag {
    std::uint16_t bit;
    const char* name;
  };
  static const Flag flags[] = {
      {kServiceGps, "GPS"},
      {kServiceGlonass, "GLONASS"},
      {kServiceBeidou, "BeiDou"},
      {kServiceGalileo, "GALILEO"},
  };

  std::string text;
  std::uint16_t known = 0;
  for (const Flag& flag : flags) {
    known = static_cast<std::uint16_t>(known | flag.bit);
    if ((service & flag.bit) != 0) {
      if (!text.empty()) {
        text += "|";
      }
      text += flag.name;
    }
  }

  if ((service & ~known) != 0) {
    text += text.empty() ? "?" : "|?";
  }
  return text;
}

const char* rmcModeName(char mode) {
  switch (static_cast<RmcMode>(mode)) {
    case RmcMode::kNoFix:
      return "no-fix";
    case RmcMode::kDeadReckoning:
      return "dead-reckoning";
    case RmcMode::kSingle:
      return "single";
    case RmcMode::kDgps:
      return "dgps";
    case RmcMode::kRtkFloat:
      return "rtk-float";
    case RmcMode::kRtkFixed:
      return "rtk-fixed";
  }
  return "unknown";
}

const char* toString(GgaQuality quality) {
  switch (quality) {
    case GgaQuality::kInvalid:
      return "invalid";
    case GgaQuality::kSingle:
      return "single";
    case GgaQuality::kDgps:
      return "dgps";
    case GgaQuality::kRtkFixed:
      return "rtk-fixed";
    case GgaQuality::kRtkFloat:
      return "rtk-float";
    case GgaQuality::kDeadReckoning:
      return "dead-reckoning";
  }
  return "unknown";
}

double GgaSentence::latitudeDegrees() const {
  return nmeaToDegrees(latitude, latitude_direction);
}

double GgaSentence::longitudeDegrees() const {
  return nmeaToDegrees(longitude, longitude_direction);
}

double RmcSentence::latitudeDegrees() const {
  // Section 3.8.5 declares these fields as degrees rather than the ddmm.mmmm
  // form used by GGA, so only the hemisphere sign is applied.
  double value = latitude;
  if (latitude_direction == 'S' || latitude_direction == 's') {
    value = -std::fabs(value);
  }
  return value;
}

double RmcSentence::longitudeDegrees() const {
  double value = longitude;
  if (longitude_direction == 'W' || longitude_direction == 'w') {
    value = -std::fabs(value);
  }
  return value;
}

// ******************** State strings ********************

const char* toString(StabilityState state) {
  switch (state) {
    case StabilityState::kAbnormal:
      return "abnormal";
    case StabilityState::kBeCareful:
      return "be careful";
    case StabilityState::kNormal:
      return "normal";
    case StabilityState::kGood:
      return "good";
    case StabilityState::kUnknown:
      break;
  }
  return "unknown";
}

StabilityState parseStabilityState(const std::string& text) {
  const std::string key = normalize(text);
  if (key == "abnormal") {
    return StabilityState::kAbnormal;
  }
  if (key == "be careful") {
    return StabilityState::kBeCareful;
  }
  if (key == "normal") {
    return StabilityState::kNormal;
  }
  if (key == "good") {
    return StabilityState::kGood;
  }
  return StabilityState::kUnknown;
}

StabilityState toStabilityState(std::uint8_t diagnostic_value) {
  if (diagnostic_value <= static_cast<std::uint8_t>(StabilityState::kGood)) {
    return static_cast<StabilityState>(diagnostic_value);
  }
  return StabilityState::kUnknown;
}

const char* toString(SourceSelection selection) {
  switch (selection) {
    case SourceSelection::kRaw:
      return "raw";
    case SourceSelection::kLioSwitched:
      return "LIO (switch)";
    case SourceSelection::kGnssSwitched:
      return "GNSS (switch)";
    case SourceSelection::kLioGnssAbnormal:
      return "LIO (gnss is abnormal)";
    case SourceSelection::kGnssLioAbnormal:
      return "GNSS (lio is abnormal)";
    case SourceSelection::kUnknown:
      break;
  }
  return "unknown";
}

const char* toString(SourceKind kind) {
  switch (kind) {
    case SourceKind::kLio:
      return "LIO";
    case SourceKind::kGnss:
      return "GNSS";
    case SourceKind::kUnknown:
      break;
  }
  return "unknown";
}

SourceInfo parseSourceInfo(const std::string& text) {
  const std::string key = normalize(text);
  SourceInfo info;

  // The leading token names the estimator in every literal of table 3-13.
  if (key.rfind("gnss", 0) == 0) {
    info.kind = SourceKind::kGnss;
  } else if (key.rfind("lio", 0) == 0) {
    info.kind = SourceKind::kLio;
  }

  if (contains(key, "raw")) {
    info.selection = SourceSelection::kRaw;
  } else if (contains(key, "switch")) {
    info.selection = info.kind == SourceKind::kGnss ? SourceSelection::kGnssSwitched
                                                    : SourceSelection::kLioSwitched;
  } else if (contains(key, "abnormal")) {
    info.selection = info.kind == SourceKind::kGnss ? SourceSelection::kGnssLioAbnormal
                                                    : SourceSelection::kLioGnssAbnormal;
  }

  return info;
}

SourceInfo toSourceInfo(std::uint8_t diagnostic_value, DataType type) {
  SourceInfo info;
  switch (diagnostic_value) {
    case 0:
      info.selection = SourceSelection::kRaw;
      // Value 0 is "LIO raw" for odometry and "GNSS raw" for fixes.
      info.kind = (type == DataType::kSwitchFix || type == DataType::kSwitchFixType ||
                   type == DataType::kFix)
                      ? SourceKind::kGnss
                      : SourceKind::kLio;
      break;
    case 1:
      info.selection = SourceSelection::kLioSwitched;
      info.kind = SourceKind::kLio;
      break;
    case 2:
      info.selection = SourceSelection::kGnssSwitched;
      info.kind = SourceKind::kGnss;
      break;
    case 3:
      info.selection = SourceSelection::kLioGnssAbnormal;
      info.kind = SourceKind::kLio;
      break;
    case 4:
      info.selection = SourceSelection::kGnssLioAbnormal;
      info.kind = SourceKind::kGnss;
      break;
    default:
      break;
  }
  return info;
}

// ******************** Diagnostics ********************

std::string Diagnostics::softwareVersion() const {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%u.%u.%u", static_cast<unsigned>(software_major),
                static_cast<unsigned>(software_minor), static_cast<unsigned>(software_patch));
  return std::string(buffer);
}

}  // namespace rsf
