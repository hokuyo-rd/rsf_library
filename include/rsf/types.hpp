// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 3.8.
//
// SPDX-License-Identifier: Apache-2.0
//
// Decoded representations of every payload the sensor emits. These structures
// are plain data with no external dependency, so they can be handed straight to
// a ROS node, serialised to JSON for a web viewer, or copied into a GPU buffer.
//
// Field widths mirror the wire format: values transmitted as Float32 stay
// `float`, values transmitted as Float64 stay `double`.

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "rsf/protocol.hpp"
#include "rsf/time.hpp"

namespace rsf {

// ******************** Geometry ********************

struct Vector3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

struct Quaternionf {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float w = 1.0f;
};

// Roll/pitch/yaw in radians, derived from `q` using the Z-Y-X convention.
Vector3f toRollPitchYaw(const Quaternionf& q);

// ******************** Odometry ********************

// Payload of kUtmOdom, kLioOdom and kSwitchOdom (section 3.8.1, 340 bytes).
//
// Covariance matrices are row major 6x6 over (x, y, z, roll, pitch, yaw) and
// (vx, vy, vz, wx, wy, wz) respectively.
struct Odometry {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;
  DataType source = DataType::kSwitchOdom;

  Vector3f position;                       // m
  Quaternionf orientation;                 // unit quaternion
  std::array<float, 36> pose_covariance{};  // m^2, m rad, rad^2

  Vector3f linear_velocity;                    // m/s
  Vector3f angular_velocity;                   // rad/s
  std::array<float, 36> velocity_covariance{};  // (m/s)^2, (m/s)(rad/s), (rad/s)^2
};

// ******************** Point cloud ********************

// Single 3D-LiDAR return (section 3.8.2, 24 bytes).
struct PointXYZIT {
  float x = 0.0f;          // m, forward in the reference frame
  float y = 0.0f;          // m
  float z = 0.0f;          // m
  float intensity = 0.0f;  // reflection strength, unitless
  std::uint32_t sec = 0;   // acquisition time of this point
  std::uint32_t nsec = 0;
};

struct PointCloud {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;
  std::vector<PointXYZIT> points;
};

// ******************** GNSS ********************

// Values of NavSatFix::status, following the sensor_msgs/NavSatStatus
// convention referenced by the specification: any value >= 0 is a usable fix.
enum class FixStatus : std::int8_t {
  kNoFix = -1,
  kFix = 0,
  kSbasFix = 1,
  kGbasFix = 2,
};

// Bit flags of NavSatFix::service.
constexpr std::uint16_t kServiceGps = 1u << 0;
constexpr std::uint16_t kServiceGlonass = 1u << 1;
constexpr std::uint16_t kServiceBeidou = 1u << 2;
constexpr std::uint16_t kServiceGalileo = 1u << 3;

enum class CovarianceType : std::uint8_t {
  kUnknown = 0,
  kApproximated = 1,
  kDiagonalKnown = 2,
  kKnown = 3,
};

const char* toString(FixStatus status);
const char* toString(CovarianceType type);

// Renders the service bit flags as text, e.g. "GPS|GLONASS". Returns "none"
// when no bit is set and appends "|?" when an undefined bit is present.
std::string gnssServiceToString(std::uint16_t service);

// Payload of kFix and kSwitchFix (section 3.8.3, 100 bytes).
struct NavSatFix {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;
  DataType source = DataType::kFix;

  double latitude = 0.0;   // degree, north positive
  double longitude = 0.0;  // degree, east positive
  double altitude = 0.0;   // m above the WGS84 ellipsoid

  // Row major 3x3 over (north, east, up) in m^2.
  std::array<double, 9> position_covariance{};

  std::int8_t status = -1;
  std::uint16_t service = 0;
  std::uint8_t position_covariance_type = 0;

  bool hasFix() const { return status >= 0; }
};

// Quality indicator of GgaSentence::position_status.
enum class GgaQuality : std::uint32_t {
  kInvalid = 0,
  kSingle = 1,
  kDgps = 2,
  kRtkFixed = 4,
  kRtkFloat = 5,
  kDeadReckoning = 6,
};

const char* toString(GgaQuality quality);

// Payload of kGga (section 3.8.4, 66 bytes).
struct GgaSentence {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;

  std::string message_id;    // e.g. "$GPGGA"
  double utc_second = 0.0;   // s
  double latitude = 0.0;     // ddmm.mmmm as transmitted
  double longitude = 0.0;    // dddmm.mmmm as transmitted
  char latitude_direction = 0;
  char longitude_direction = 0;
  char altitude_units = 0;    // always 'M'
  char undulation_units = 0;  // always 'M'
  std::uint32_t position_status = 0;
  std::uint32_t num_satellites = 0;
  float hdop = 0.0f;
  float altitude = 0.0f;    // m above mean sea level
  float undulation = 0.0f;  // m, geoid separation
  std::uint32_t diff_age = 0;
  std::string station_id;

  // Signed decimal degrees, combining the ddmm.mmmm value with its direction.
  double latitudeDegrees() const;
  double longitudeDegrees() const;
  GgaQuality quality() const { return static_cast<GgaQuality>(position_status); }
  const char* qualityName() const { return toString(quality()); }
};

// Positioning mode carried by RmcSentence::mode (section 3.8.5).
enum class RmcMode : char {
  kNoFix = 'N',
  kDeadReckoning = 'E',
  kSingle = 'A',
  kDgps = 'D',
  kRtkFloat = 'F',
  kRtkFixed = 'R',
};

// Tolerant of characters outside the table, which are reported as "unknown".
const char* rmcModeName(char mode);

// Payload of kRmc (section 3.8.5, 75 bytes).
struct RmcSentence {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;

  std::string message_id;
  double utc_second = 0.0;
  double latitude = 0.0;   // degree as transmitted
  double longitude = 0.0;  // degree as transmitted
  char latitude_direction = 0;
  char longitude_direction = 0;
  double speed = 0.0;  // knots
  double track = 0.0;  // degree, true north, clockwise
  std::string date;    // "ddmmyy"
  double magnetic_variation = 0.0;
  char magnetic_variation_direction = 0;
  char status = 0;  // unused by the sensor, fixed 'V'
  char mode = 0;    // N/E/A/D/F/R, see section 3.8.5

  double latitudeDegrees() const;
  double longitudeDegrees() const;
  double speedMetersPerSecond() const { return speed * 0.514444; }
  const char* modeName() const { return rmcModeName(mode); }
};

// Payload of kZda (section 3.8.6, 16 bytes).
struct ZdaSentence {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;

  std::string message_id;
  std::uint32_t utc_second = 0;
  std::uint8_t day = 0;
  std::uint8_t month = 0;
  std::uint16_t year = 0;
  std::int8_t hour_offset_gmt = 0;    // always 0
  std::uint8_t minute_offset_gmt = 0;  // always 0
};

// ******************** IMU ********************

// Payload of kImu (section 3.8.7, 148 bytes).
//
// Measurements are expressed in the IMU frame, which is rotated with respect to
// the LiDAR frame: IMU (x, y, z) corresponds to LiDAR (y, z, x). The
// orientation quaternion and all covariance matrices are declared unsupported
// by the specification and are reported as transmitted.
struct Imu {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;

  Quaternionf orientation;      // unsupported
  Vector3f angular_velocity;    // rad/s
  Vector3f linear_acceleration; // m/s^2

  std::array<float, 9> orientation_covariance{};          // unsupported
  std::array<float, 9> angular_velocity_covariance{};      // unsupported
  std::array<float, 9> linear_acceleration_covariance{};   // unsupported
};

// Re-expresses IMU measurements in the LiDAR frame, applying the
// IMU (x, y, z) -> LiDAR (y, z, x) axis mapping from section 3.8.7.
Vector3f imuToLidarFrame(const Vector3f& imu_vector);

// ******************** State strings ********************

// Content of kSwitchOdomState and kSwitchFixState (section 3.8.8) and the
// matching odometry_state / gnss_state diagnostic values.
enum class StabilityState : std::uint8_t {
  kAbnormal = 0,    // "abnormal"
  kBeCareful = 1,   // "be careful"
  kNormal = 2,      // "normal"
  kGood = 3,        // "good"
  kUnknown = 255,
};

const char* toString(StabilityState state);
StabilityState parseStabilityState(const std::string& text);
StabilityState toStabilityState(std::uint8_t diagnostic_value);

// Content of kSwitchOdomType and kSwitchFixType (section 3.8.9) and the
// matching odometry_type / gnss_type diagnostic values.
enum class SourceSelection : std::uint8_t {
  kRaw = 0,               // "LIO raw" / "GNSS raw"
  kLioSwitched = 1,       // "LIO (switch)"
  kGnssSwitched = 2,      // "GNSS (switch)"
  kLioGnssAbnormal = 3,   // "LIO ( gnss is abnormal )"
  kGnssLioAbnormal = 4,   // "GNSS ( lio is abnormal )"
  kUnknown = 255,
};

// Which estimator actually produced the reported pose.
enum class SourceKind : std::uint8_t {
  kLio,
  kGnss,
  kUnknown,
};

const char* toString(SourceSelection selection);
const char* toString(SourceKind kind);

struct SourceInfo {
  SourceSelection selection = SourceSelection::kUnknown;
  SourceKind kind = SourceKind::kUnknown;
};

// Parses the text sent by the sensor. Matching is tolerant of spacing and
// capitalisation differences, because the character counts printed in table
// 3-13 do not agree with the literals themselves.
SourceInfo parseSourceInfo(const std::string& text);

// `type` selects the interpretation of selection value 0, which is "LIO raw"
// for odometry and "GNSS raw" for fixes.
SourceInfo toSourceInfo(std::uint8_t diagnostic_value, DataType type);

// ******************** Diagnostics ********************

// Payload of kDiagnosticsArray (section 3.8.10, 43 bytes).
struct Diagnostics {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;

  std::uint32_t ip_address_raw = 0;  // as transmitted
  std::string ip_address;            // dotted quad, octets in wire order
  std::uint16_t port = 0;
  std::string product_name;
  std::uint8_t software_major = 0;
  std::uint8_t software_minor = 0;
  std::uint8_t software_patch = 0;
  std::string device_id;         // serial number
  std::uint8_t device_status = 0;  // 0 healthy, 1 fault
  std::uint32_t device_temperature = 0;  // degree Celsius, CPU
  std::uint8_t cpu_usage = 0;            // percent
  std::uint64_t elapsed_time = 0;        // s since boot

  std::uint8_t odometry_state = 0;
  std::uint8_t odometry_type = 0;
  std::uint8_t gnss_state = 0;
  std::uint8_t gnss_type = 0;

  bool healthy() const { return device_status == 0; }
  std::string softwareVersion() const;

  StabilityState odometryState() const { return toStabilityState(odometry_state); }
  StabilityState gnssState() const { return toStabilityState(gnss_state); }
  SourceInfo odometrySource() const { return toSourceInfo(odometry_type, DataType::kSwitchOdom); }
  SourceInfo gnssSource() const { return toSourceInfo(gnss_type, DataType::kSwitchFix); }
};

// ******************** Text payloads ********************

// Common carrier for kSwitchOdomState, kSwitchOdomType, kSwitchFixState and
// kSwitchFixType, keeping the raw text alongside the parsed value.
struct TextStatus {
  // The timestamp to use. Which clock it comes from is set by
  // ClientConfig::stamp_source; sensor_stamp always keeps the wire value.
  Timestamp stamp;
  // The timestamp the sensor put on the wire, whatever stamp_source says.
  Timestamp sensor_stamp;
  DataType source = DataType::kSwitchOdomState;
  std::string text;
};

}  // namespace rsf
