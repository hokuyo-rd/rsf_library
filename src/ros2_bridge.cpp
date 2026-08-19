// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/ros2_bridge.hpp"

#include <string>
#include <utility>

#include "rsf/byte_order.hpp"
#include "rsf/cdr.hpp"

namespace rsf {
namespace ros2 {
namespace {

// The schema of an MCAP channel is the message definition followed by every
// definition it refers to, each introduced by a separator line. The fragments
// are macros rather than constants so that the compiler concatenates them into
// one literal per message type instead of the code assembling strings at run
// time.
#define RSF_MSG_SEPARATOR "================================================================================\n"

#define RSF_DEP_TIME                              \
  RSF_MSG_SEPARATOR "MSG: builtin_interfaces/msg/Time\n" \
  "int32 sec\n"                                   \
  "uint32 nanosec\n"

#define RSF_DEP_HEADER                       \
  RSF_MSG_SEPARATOR "MSG: std_msgs/msg/Header\n" \
  "builtin_interfaces/Time stamp\n"          \
  "string frame_id\n"

#define RSF_DEP_VECTOR3                             \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/Vector3\n" \
  "float64 x\n"                                     \
  "float64 y\n"                                     \
  "float64 z\n"

#define RSF_DEP_POINT                             \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/Point\n" \
  "float64 x\n"                                   \
  "float64 y\n"                                   \
  "float64 z\n"

#define RSF_DEP_QUATERNION                             \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/Quaternion\n" \
  "float64 x 0\n"                                      \
  "float64 y 0\n"                                      \
  "float64 z 0\n"                                      \
  "float64 w 1\n"

#define RSF_DEP_POSE                             \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/Pose\n" \
  "Point position\n"                             \
  "Quaternion orientation\n"

#define RSF_DEP_POSE_WITH_COVARIANCE                            \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/PoseWithCovariance\n"   \
  "Pose pose\n"                                                 \
  "float64[36] covariance\n"

#define RSF_DEP_TWIST                             \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/Twist\n" \
  "Vector3  linear\n"                             \
  "Vector3  angular\n"

#define RSF_DEP_TWIST_WITH_COVARIANCE                            \
  RSF_MSG_SEPARATOR "MSG: geometry_msgs/msg/TwistWithCovariance\n"   \
  "Twist twist\n"                                                \
  "float64[36] covariance\n"

#define RSF_DEP_NAV_SAT_STATUS                             \
  RSF_MSG_SEPARATOR "MSG: sensor_msgs/msg/NavSatStatus\n"     \
  "int8 STATUS_NO_FIX=-1\n"                                \
  "int8 STATUS_FIX=0\n"                                    \
  "int8 STATUS_SBAS_FIX=1\n"                               \
  "int8 STATUS_GBAS_FIX=2\n"                               \
  "int8 status\n"                                          \
  "uint16 SERVICE_GPS=1\n"                                 \
  "uint16 SERVICE_GLONASS=2\n"                             \
  "uint16 SERVICE_COMPASS=4\n"                             \
  "uint16 SERVICE_GALILEO=8\n"                             \
  "uint16 service\n"

#define RSF_DEP_POINT_FIELD                             \
  RSF_MSG_SEPARATOR "MSG: sensor_msgs/msg/PointField\n"     \
  "uint8 INT8=1\n"                                      \
  "uint8 UINT8=2\n"                                     \
  "uint8 INT16=3\n"                                     \
  "uint8 UINT16=4\n"                                    \
  "uint8 INT32=5\n"                                     \
  "uint8 UINT32=6\n"                                    \
  "uint8 FLOAT32=7\n"                                   \
  "uint8 FLOAT64=8\n"                                   \
  "string name\n"                                       \
  "uint32 offset\n"                                     \
  "uint8 datatype\n"                                    \
  "uint32 count\n"

#define RSF_DEP_KEY_VALUE                              \
  RSF_MSG_SEPARATOR "MSG: diagnostic_msgs/msg/KeyValue\n"  \
  "string key\n"                                       \
  "string value\n"

#define RSF_DEP_DIAGNOSTIC_STATUS                             \
  RSF_MSG_SEPARATOR "MSG: diagnostic_msgs/msg/DiagnosticStatus\n" \
  "byte OK=0\n"                                               \
  "byte WARN=1\n"                                             \
  "byte ERROR=2\n"                                            \
  "byte STALE=3\n"                                            \
  "byte level\n"                                              \
  "string name\n"                                             \
  "string message\n"                                          \
  "string hardware_id\n"                                      \
  "KeyValue[] values\n"

const char* const kOdometrySchema =
    "std_msgs/Header header\n"
    "string child_frame_id\n"
    "geometry_msgs/PoseWithCovariance pose\n"
    "geometry_msgs/TwistWithCovariance twist\n" RSF_DEP_HEADER RSF_DEP_TIME
        RSF_DEP_POSE_WITH_COVARIANCE RSF_DEP_POSE RSF_DEP_POINT RSF_DEP_QUATERNION
            RSF_DEP_TWIST_WITH_COVARIANCE RSF_DEP_TWIST RSF_DEP_VECTOR3;

const char* const kPointCloud2Schema =
    "std_msgs/Header header\n"
    "uint32 height\n"
    "uint32 width\n"
    "PointField[] fields\n"
    "bool is_bigendian\n"
    "uint32 point_step\n"
    "uint32 row_step\n"
    "uint8[] data\n"
    "bool is_dense\n" RSF_DEP_HEADER RSF_DEP_TIME RSF_DEP_POINT_FIELD;

const char* const kImuSchema =
    "std_msgs/Header header\n"
    "geometry_msgs/Quaternion orientation\n"
    "float64[9] orientation_covariance\n"
    "geometry_msgs/Vector3 angular_velocity\n"
    "float64[9] angular_velocity_covariance\n"
    "geometry_msgs/Vector3 linear_acceleration\n"
    "float64[9] linear_acceleration_covariance\n" RSF_DEP_HEADER RSF_DEP_TIME RSF_DEP_QUATERNION
        RSF_DEP_VECTOR3;

const char* const kNavSatFixSchema =
    "std_msgs/Header header\n"
    "NavSatStatus status\n"
    "float64 latitude\n"
    "float64 longitude\n"
    "float64 altitude\n"
    "float64[9] position_covariance\n"
    "uint8 COVARIANCE_TYPE_UNKNOWN=0\n"
    "uint8 COVARIANCE_TYPE_APPROXIMATED=1\n"
    "uint8 COVARIANCE_TYPE_DIAGONAL_KNOWN=2\n"
    "uint8 COVARIANCE_TYPE_KNOWN=3\n"
    "uint8 position_covariance_type\n" RSF_DEP_HEADER RSF_DEP_TIME RSF_DEP_NAV_SAT_STATUS;

const char* const kGpggaSchema =
    "std_msgs/Header header\n"
    "string message_id\n"
    "float64 utc_seconds\n"
    "float64 lat\n"
    "float64 lon\n"
    "string lat_dir\n"
    "string lon_dir\n"
    "uint32 gps_qual\n"
    "uint32 num_sats\n"
    "float32 hdop\n"
    "float32 alt\n"
    "string altitude_units\n"
    "float32 undulation\n"
    "string undulation_units\n"
    "uint32 diff_age\n"
    "string station_id\n" RSF_DEP_HEADER RSF_DEP_TIME;

const char* const kGprmcSchema =
    "std_msgs/Header header\n"
    "string message_id\n"
    "float64 utc_seconds\n"
    "string position_status\n"
    "float64 lat\n"
    "float64 lon\n"
    "string lat_dir\n"
    "string lon_dir\n"
    "float32 speed\n"
    "float32 track\n"
    "string date\n"
    "float32 mag_var\n"
    "string mag_var_direction\n"
    "string mode_indicator\n" RSF_DEP_HEADER RSF_DEP_TIME;

const char* const kGpzdaSchema =
    "std_msgs/Header header\n"
    "string message_id\n"
    "float64 utc_seconds\n"
    "uint8 day\n"
    "uint8 month\n"
    "uint16 year\n"
    "int8 hour_offset_gmt\n"
    "uint8 minute_offset_gmt\n" RSF_DEP_HEADER RSF_DEP_TIME;

const char* const kStringSchema = "string data\n";

const char* const kDiagnosticArraySchema =
    "std_msgs/Header header\n"
    "DiagnosticStatus[] status\n" RSF_DEP_HEADER RSF_DEP_TIME RSF_DEP_DIAGNOSTIC_STATUS
        RSF_DEP_KEY_VALUE;

// Constants of sensor_msgs/PointField, repeated so that no ROS header is
// needed to write the point cloud fields.
constexpr std::uint8_t kPointFieldUint32 = 6;
constexpr std::uint8_t kPointFieldFloat32 = 7;

// diagnostic_msgs/DiagnosticStatus levels.
constexpr std::uint8_t kDiagnosticOk = 0;
constexpr std::uint8_t kDiagnosticWarn = 1;

// The protocol stores single characters where the nmea_msgs definitions
// declare strings. An unset character becomes an empty string rather than a
// string holding a NUL.
std::string charToString(char value) {
  return value == '\0' ? std::string() : std::string(1, value);
}

void writeHeader(CdrWriter& writer, const Timestamp& stamp, const std::string& frame_id) {
  writer.time(stamp.sec, stamp.nsec);
  writer.string(frame_id);
}

}  // namespace

// ******************** Type registry ********************

const char* typeName(DataType type) {
  switch (type) {
    case DataType::kFix:
    case DataType::kSwitchFix:
      return "sensor_msgs/msg/NavSatFix";
    case DataType::kGga:
      return "nmea_msgs/msg/Gpgga";
    case DataType::kRmc:
      return "nmea_msgs/msg/Gprmc";
    case DataType::kZda:
      return "nmea_msgs/msg/Gpzda";
    case DataType::kHokuyoCloud2:
      return "sensor_msgs/msg/PointCloud2";
    case DataType::kImu:
      return "sensor_msgs/msg/Imu";
    case DataType::kLioOdom:
    case DataType::kUtmOdom:
    case DataType::kSwitchOdom:
      return "nav_msgs/msg/Odometry";
    case DataType::kSwitchOdomState:
    case DataType::kSwitchOdomType:
    case DataType::kSwitchFixState:
    case DataType::kSwitchFixType:
      return "std_msgs/msg/String";
    case DataType::kDiagnosticsArray:
      return "diagnostic_msgs/msg/DiagnosticArray";
  }
  return "";
}

const char* schemaText(DataType type) {
  switch (type) {
    case DataType::kFix:
    case DataType::kSwitchFix:
      return kNavSatFixSchema;
    case DataType::kGga:
      return kGpggaSchema;
    case DataType::kRmc:
      return kGprmcSchema;
    case DataType::kZda:
      return kGpzdaSchema;
    case DataType::kHokuyoCloud2:
      return kPointCloud2Schema;
    case DataType::kImu:
      return kImuSchema;
    case DataType::kLioOdom:
    case DataType::kUtmOdom:
    case DataType::kSwitchOdom:
      return kOdometrySchema;
    case DataType::kSwitchOdomState:
    case DataType::kSwitchOdomType:
    case DataType::kSwitchFixState:
    case DataType::kSwitchFixType:
      return kStringSchema;
    case DataType::kDiagnosticsArray:
      return kDiagnosticArraySchema;
  }
  return "";
}

const char* defaultTopic(DataType type) {
  switch (type) {
    case DataType::kFix:
      return "/rsf/nav_sat_fix";
    case DataType::kGga:
      return "/rsf/gpgga";
    case DataType::kRmc:
      return "/rsf/gprmc";
    case DataType::kZda:
      return "/rsf/gpzda";
    case DataType::kHokuyoCloud2:
      return "/rsf/hokuyo_cloud2";
    case DataType::kImu:
      return "/rsf/imu";
    case DataType::kLioOdom:
      return "/rsf/lio_imu_rate_odom";
    case DataType::kSwitchFix:
      return "/rsf/rsf_fix";
    case DataType::kUtmOdom:
      return "/rsf/utm_coord_odom";
    case DataType::kSwitchOdom:
      return "/rsf/rsf_odom";
    case DataType::kSwitchOdomState:
      return "/rsf/rsf_odom_state";
    case DataType::kSwitchOdomType:
      return "/rsf/rsf_odom_type";
    case DataType::kSwitchFixState:
      return "/rsf/rsf_fix_state";
    case DataType::kSwitchFixType:
      return "/rsf/rsf_fix_type";
    case DataType::kDiagnosticsArray:
      return "/rsf/diagnostics";
  }
  return "";
}

// ******************** Frames ********************

const std::string& frameFor(DataType type, const FrameIds& frames) {
  static const std::string empty;
  switch (type) {
    case DataType::kUtmOdom:
      return frames.utm;
    case DataType::kLioOdom:
    case DataType::kSwitchOdom:
      return frames.odom;
    case DataType::kHokuyoCloud2:
      return frames.lidar;
    case DataType::kImu:
      return frames.imu;
    case DataType::kFix:
    case DataType::kSwitchFix:
    case DataType::kGga:
    case DataType::kRmc:
    case DataType::kZda:
      return frames.gnss;
    default:
      // The state and type strings carry no header, and the diagnostics
      // header is published with an empty frame by the ROS 2 node.
      return empty;
  }
}

const std::string& childFrame(DataType type, const FrameIds& frames) {
  static const std::string empty;
  switch (type) {
    case DataType::kUtmOdom:
    case DataType::kLioOdom:
    case DataType::kSwitchOdom:
      return frames.lidar;
    default:
      return empty;
  }
}

// ******************** Encoders ********************

void encodeOdometry(const Odometry& odometry, const std::string& frame_id,
                    const std::string& child_frame_id, std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, odometry.stamp, frame_id);
  writer.string(child_frame_id);

  writer.f64(odometry.position.x);
  writer.f64(odometry.position.y);
  writer.f64(odometry.position.z);
  writer.f64(odometry.orientation.x);
  writer.f64(odometry.orientation.y);
  writer.f64(odometry.orientation.z);
  writer.f64(odometry.orientation.w);
  writer.f64ArrayFromFloat(odometry.pose_covariance.data(), odometry.pose_covariance.size());

  writer.f64(odometry.linear_velocity.x);
  writer.f64(odometry.linear_velocity.y);
  writer.f64(odometry.linear_velocity.z);
  writer.f64(odometry.angular_velocity.x);
  writer.f64(odometry.angular_velocity.y);
  writer.f64(odometry.angular_velocity.z);
  writer.f64ArrayFromFloat(odometry.velocity_covariance.data(), odometry.velocity_covariance.size());
}

void encodePointCloud(const PointCloud& cloud, const std::string& frame_id,
                      std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, cloud.stamp, frame_id);

  const std::uint32_t width = static_cast<std::uint32_t>(cloud.points.size());
  writer.u32(1);      // height: an unordered cloud is one row
  writer.u32(width);  // width

  const char* const names[6] = {"x", "y", "z", "intensity", "sec", "nsec"};
  const std::uint32_t offsets[6] = {point_layout::kOffsetX,    point_layout::kOffsetY,
                                    point_layout::kOffsetZ,    point_layout::kOffsetIntensity,
                                    point_layout::kOffsetSec,  point_layout::kOffsetNsec};
  const std::uint8_t datatypes[6] = {kPointFieldFloat32, kPointFieldFloat32, kPointFieldFloat32,
                                     kPointFieldFloat32, kPointFieldUint32,  kPointFieldUint32};
  writer.sequenceLength(6);
  for (std::size_t i = 0; i < 6; ++i) {
    writer.string(names[i]);
    writer.u32(offsets[i]);
    writer.u8(datatypes[i]);
    writer.u32(1);  // count
  }

  writer.boolean(false);  // is_bigendian
  writer.u32(point_layout::kPointStep);
  writer.u32(point_layout::kPointStep * width);  // row_step

  // The points are written field by field in little-endian order, which is
  // what is_bigendian promises, rather than by copying the memory layout of
  // PointXYZIT.
  std::vector<std::uint8_t> points(static_cast<std::size_t>(point_layout::kPointStep) *
                                   cloud.points.size());
  std::uint8_t* cursor = points.data();
  for (const PointXYZIT& point : cloud.points) {
    writeF32(cursor + point_layout::kOffsetX, point.x);
    writeF32(cursor + point_layout::kOffsetY, point.y);
    writeF32(cursor + point_layout::kOffsetZ, point.z);
    writeF32(cursor + point_layout::kOffsetIntensity, point.intensity);
    writeU32(cursor + point_layout::kOffsetSec, point.sec);
    writeU32(cursor + point_layout::kOffsetNsec, point.nsec);
    cursor += point_layout::kPointStep;
  }
  writer.sequenceLength(points.size());
  writer.byteArray(points.data(), points.size());

  writer.boolean(true);  // is_dense
}

void encodeImu(const Imu& imu, const std::string& frame_id, std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, imu.stamp, frame_id);

  writer.f64(imu.orientation.x);
  writer.f64(imu.orientation.y);
  writer.f64(imu.orientation.z);
  writer.f64(imu.orientation.w);
  writer.f64ArrayFromFloat(imu.orientation_covariance.data(), imu.orientation_covariance.size());

  writer.f64(imu.angular_velocity.x);
  writer.f64(imu.angular_velocity.y);
  writer.f64(imu.angular_velocity.z);
  writer.f64ArrayFromFloat(imu.angular_velocity_covariance.data(),
                           imu.angular_velocity_covariance.size());

  writer.f64(imu.linear_acceleration.x);
  writer.f64(imu.linear_acceleration.y);
  writer.f64(imu.linear_acceleration.z);
  writer.f64ArrayFromFloat(imu.linear_acceleration_covariance.data(),
                           imu.linear_acceleration_covariance.size());
}

void encodeNavSatFix(const NavSatFix& fix, const std::string& frame_id,
                     std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, fix.stamp, frame_id);

  writer.i8(fix.status);
  writer.u16(fix.service);

  writer.f64(fix.latitude);
  writer.f64(fix.longitude);
  writer.f64(fix.altitude);
  writer.f64Array(fix.position_covariance.data(), fix.position_covariance.size());
  writer.u8(fix.position_covariance_type);
}

void encodeGga(const GgaSentence& gga, const std::string& frame_id,
               std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, gga.stamp, frame_id);

  writer.string(gga.message_id);
  writer.f64(gga.utc_second);
  // Latitude and longitude stay in the transmitted ddmm.mmmm form, which is
  // what the nmea_msgs definition expects.
  writer.f64(gga.latitude);
  writer.f64(gga.longitude);
  writer.string(charToString(gga.latitude_direction));
  writer.string(charToString(gga.longitude_direction));
  writer.u32(gga.position_status);
  writer.u32(gga.num_satellites);
  writer.f32(gga.hdop);
  writer.f32(gga.altitude);
  writer.string(charToString(gga.altitude_units));
  writer.f32(gga.undulation);
  writer.string(charToString(gga.undulation_units));
  writer.u32(gga.diff_age);
  writer.string(gga.station_id);
}

void encodeRmc(const RmcSentence& rmc, const std::string& frame_id,
               std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, rmc.stamp, frame_id);

  writer.string(rmc.message_id);
  writer.f64(rmc.utc_second);
  writer.string(charToString(rmc.status));
  // Section 3.8.5 transmits degrees rather than the ddmm.mmmm used by GGA.
  writer.f64(rmc.latitude);
  writer.f64(rmc.longitude);
  writer.string(charToString(rmc.latitude_direction));
  writer.string(charToString(rmc.longitude_direction));
  writer.f32(static_cast<float>(rmc.speed));
  writer.f32(static_cast<float>(rmc.track));
  writer.string(rmc.date);
  writer.f32(static_cast<float>(rmc.magnetic_variation));
  writer.string(charToString(rmc.magnetic_variation_direction));
  writer.string(charToString(rmc.mode));
}

void encodeZda(const ZdaSentence& zda, const std::string& frame_id,
               std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, zda.stamp, frame_id);

  writer.string(zda.message_id);
  writer.f64(static_cast<double>(zda.utc_second));
  writer.u8(zda.day);
  writer.u8(zda.month);
  writer.u16(zda.year);
  writer.i8(zda.hour_offset_gmt);
  writer.u8(zda.minute_offset_gmt);
}

void encodeString(const std::string& text, std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writer.string(text);
}

void encodeDiagnostics(const Diagnostics& diagnostics, const std::string& status_name,
                       std::vector<std::uint8_t>& out) {
  CdrWriter writer(out);
  writeHeader(writer, diagnostics.stamp, std::string());

  writer.sequenceLength(1);  // one DiagnosticStatus
  writer.u8(diagnostics.healthy() ? kDiagnosticOk : kDiagnosticWarn);
  writer.string(status_name);
  writer.string(diagnostics.healthy() ? "OK" : "device reports a fault");
  writer.string(diagnostics.device_id);

  // The same key/value set the ROS 2 node publishes: raw values first, then
  // the decoded names alongside them.
  const std::pair<std::string, std::string> values[] = {
      {"ip_address", diagnostics.ip_address},
      {"ip_port", std::to_string(diagnostics.port)},
      {"product_name", diagnostics.product_name},
      {"firmware_version", diagnostics.softwareVersion()},
      {"device_id", diagnostics.device_id},
      {"device_status", std::to_string(static_cast<int>(diagnostics.device_status))},
      {"device_temperature", std::to_string(diagnostics.device_temperature)},
      {"cpu_usage", std::to_string(static_cast<int>(diagnostics.cpu_usage))},
      {"elapsed_time", std::to_string(diagnostics.elapsed_time)},
      {"odometry_state", std::to_string(static_cast<int>(diagnostics.odometry_state))},
      {"odometry_type", std::to_string(static_cast<int>(diagnostics.odometry_type))},
      {"gnss_state", std::to_string(static_cast<int>(diagnostics.gnss_state))},
      {"gnss_type", std::to_string(static_cast<int>(diagnostics.gnss_type))},
      {"odometry_state_text", toString(diagnostics.odometryState())},
      {"odometry_source", toString(diagnostics.odometrySource().kind)},
      {"gnss_state_text", toString(diagnostics.gnssState())},
      {"gnss_source", toString(diagnostics.gnssSource().kind)},
  };
  const std::size_t count = sizeof(values) / sizeof(values[0]);
  writer.sequenceLength(count);
  for (std::size_t i = 0; i < count; ++i) {
    writer.string(values[i].first);
    writer.string(values[i].second);
  }
}

#undef RSF_MSG_SEPARATOR
#undef RSF_DEP_TIME
#undef RSF_DEP_HEADER
#undef RSF_DEP_VECTOR3
#undef RSF_DEP_POINT
#undef RSF_DEP_QUATERNION
#undef RSF_DEP_POSE
#undef RSF_DEP_POSE_WITH_COVARIANCE
#undef RSF_DEP_TWIST
#undef RSF_DEP_TWIST_WITH_COVARIANCE
#undef RSF_DEP_NAV_SAT_STATUS
#undef RSF_DEP_POINT_FIELD
#undef RSF_DEP_KEY_VALUE
#undef RSF_DEP_DIAGNOSTIC_STATUS

}  // namespace ros2
}  // namespace rsf
