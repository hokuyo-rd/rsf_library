// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/encoder.hpp"

#include "rsf/byte_order.hpp"

namespace rsf {
namespace encode {

void odometry(const Odometry& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kOdometry);

  ByteWriter w(out);
  w.f32(value.position.x);
  w.f32(value.position.y);
  w.f32(value.position.z);
  w.f32(value.orientation.x);
  w.f32(value.orientation.y);
  w.f32(value.orientation.z);
  w.f32(value.orientation.w);
  w.f32Array(value.pose_covariance);
  w.f32(value.linear_velocity.x);
  w.f32(value.linear_velocity.y);
  w.f32(value.linear_velocity.z);
  w.f32(value.angular_velocity.x);
  w.f32(value.angular_velocity.y);
  w.f32(value.angular_velocity.z);
  w.f32Array(value.velocity_covariance);
}

void pointCloud(const PointCloud& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(value.points.size() * payload_size::kPoint);

  ByteWriter w(out);
  for (const PointXYZIT& point : value.points) {
    w.f32(point.x);
    w.f32(point.y);
    w.f32(point.z);
    w.f32(point.intensity);
    w.u32(point.sec);
    w.u32(point.nsec);
  }
}

void navSatFix(const NavSatFix& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kNavSatFix);

  ByteWriter w(out);
  w.f64(value.latitude);
  w.f64(value.longitude);
  w.f64(value.altitude);
  w.f64Array(value.position_covariance);
  w.i8(value.status);
  w.u16(value.service);
  w.u8(value.position_covariance_type);
}

void gga(const GgaSentence& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kGga);

  ByteWriter w(out);
  w.fixedString(value.message_id, 6);
  w.f64(value.utc_second);
  w.f64(value.latitude);
  w.f64(value.longitude);
  w.ch(value.latitude_direction);
  w.ch(value.longitude_direction);
  w.ch(value.altitude_units);
  w.ch(value.undulation_units);
  w.u32(value.position_status);
  w.u32(value.num_satellites);
  w.f32(value.hdop);
  w.f32(value.altitude);
  w.f32(value.undulation);
  w.u32(value.diff_age);
  w.fixedString(value.station_id, 8);
}

void rmc(const RmcSentence& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kRmc);

  ByteWriter w(out);
  w.fixedString(value.message_id, 6);
  w.f64(value.utc_second);
  w.f64(value.latitude);
  w.f64(value.longitude);
  w.ch(value.latitude_direction);
  w.ch(value.longitude_direction);
  w.f64(value.speed);
  w.f64(value.track);
  w.fixedString(value.date, 16);
  w.f64(value.magnetic_variation);
  w.ch(value.magnetic_variation_direction);
  w.ch(value.status);
  w.ch(value.mode);
}

void zda(const ZdaSentence& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kZda);

  ByteWriter w(out);
  w.fixedString(value.message_id, 6);
  w.u32(value.utc_second);
  w.u8(value.day);
  w.u8(value.month);
  w.u16(value.year);
  w.i8(value.hour_offset_gmt);
  w.u8(value.minute_offset_gmt);
}

void imu(const Imu& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kImu);

  ByteWriter w(out);
  w.f32(value.orientation.x);
  w.f32(value.orientation.y);
  w.f32(value.orientation.z);
  w.f32(value.orientation.w);
  w.f32(value.angular_velocity.x);
  w.f32(value.angular_velocity.y);
  w.f32(value.angular_velocity.z);
  w.f32(value.linear_acceleration.x);
  w.f32(value.linear_acceleration.y);
  w.f32(value.linear_acceleration.z);
  w.f32Array(value.orientation_covariance);
  w.f32Array(value.angular_velocity_covariance);
  w.f32Array(value.linear_acceleration_covariance);
}

void diagnostics(const Diagnostics& value, std::vector<std::uint8_t>& out) {
  out.clear();
  out.reserve(payload_size::kDiagnostics);

  ByteWriter w(out);
  w.u32(value.ip_address_raw);
  w.u16(value.port);
  w.fixedString(value.product_name, 8);
  w.u8(value.software_major);
  w.u8(value.software_minor);
  w.u8(value.software_patch);
  w.fixedString(value.device_id, 8);
  w.u8(value.device_status);
  w.u32(value.device_temperature);
  w.u8(value.cpu_usage);
  w.u64(value.elapsed_time);
  w.u8(value.odometry_state);
  w.u8(value.odometry_type);
  w.u8(value.gnss_state);
  w.u8(value.gnss_type);
}

void text(const std::string& value, std::vector<std::uint8_t>& out) {
  out.assign(value.begin(), value.end());
}

}  // namespace encode
}  // namespace rsf
