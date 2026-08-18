// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/decoder.hpp"

#include <cstdio>

#include "rsf/byte_order.hpp"

namespace rsf {
namespace decode {

bool odometry(const std::uint8_t* data, std::size_t size, Odometry& out) {
  if (data == nullptr || size != payload_size::kOdometry) {
    return false;
  }

  ByteReader r(data, size);
  out.position.x = r.f32();
  out.position.y = r.f32();
  out.position.z = r.f32();
  out.orientation.x = r.f32();
  out.orientation.y = r.f32();
  out.orientation.z = r.f32();
  out.orientation.w = r.f32();
  r.f32Array(out.pose_covariance);
  out.linear_velocity.x = r.f32();
  out.linear_velocity.y = r.f32();
  out.linear_velocity.z = r.f32();
  out.angular_velocity.x = r.f32();
  out.angular_velocity.y = r.f32();
  out.angular_velocity.z = r.f32();
  r.f32Array(out.velocity_covariance);

  return r.ok();
}

bool pointCloud(const std::uint8_t* data, std::size_t size, PointCloud& out) {
  if (data == nullptr) {
    return false;
  }

  std::size_t offset = 0;
  std::size_t count = 0;

  if (size % payload_size::kPoint == 0) {
    // Specification form: a bare POINTXYZIT array.
    count = size / payload_size::kPoint;
  } else if (size >= sizeof(std::uint32_t) &&
             (size - sizeof(std::uint32_t)) % payload_size::kPoint == 0) {
    // Legacy form: Uint32 point count followed by the array. Accepted only when
    // the declared count matches the payload length.
    const std::size_t declared = readU32(data);
    count = (size - sizeof(std::uint32_t)) / payload_size::kPoint;
    if (declared != count) {
      return false;
    }
    offset = sizeof(std::uint32_t);
  } else {
    return false;
  }

  out.points.clear();
  out.points.resize(count);

  ByteReader r(data + offset, size - offset);
  for (std::size_t i = 0; i < count; ++i) {
    PointXYZIT& p = out.points[i];
    p.x = r.f32();
    p.y = r.f32();
    p.z = r.f32();
    p.intensity = r.f32();
    p.sec = r.u32();
    p.nsec = r.u32();
  }

  return r.ok();
}

bool navSatFix(const std::uint8_t* data, std::size_t size, NavSatFix& out) {
  if (data == nullptr || size != payload_size::kNavSatFix) {
    return false;
  }

  ByteReader r(data, size);
  out.latitude = r.f64();
  out.longitude = r.f64();
  out.altitude = r.f64();
  r.f64Array(out.position_covariance);
  out.status = r.i8();
  out.service = r.u16();
  out.position_covariance_type = r.u8();

  return r.ok();
}

bool gga(const std::uint8_t* data, std::size_t size, GgaSentence& out) {
  if (data == nullptr || size != payload_size::kGga) {
    return false;
  }

  ByteReader r(data, size);
  out.message_id = r.fixedString(6);
  out.utc_second = r.f64();
  out.latitude = r.f64();
  out.longitude = r.f64();
  out.latitude_direction = r.ch();
  out.longitude_direction = r.ch();
  out.altitude_units = r.ch();
  out.undulation_units = r.ch();
  out.position_status = r.u32();
  out.num_satellites = r.u32();
  out.hdop = r.f32();
  out.altitude = r.f32();
  out.undulation = r.f32();
  out.diff_age = r.u32();
  out.station_id = r.fixedString(8);

  return r.ok();
}

bool rmc(const std::uint8_t* data, std::size_t size, RmcSentence& out) {
  if (data == nullptr || size != payload_size::kRmc) {
    return false;
  }

  ByteReader r(data, size);
  out.message_id = r.fixedString(6);
  out.utc_second = r.f64();
  out.latitude = r.f64();
  out.longitude = r.f64();
  out.latitude_direction = r.ch();
  out.longitude_direction = r.ch();
  out.speed = r.f64();
  out.track = r.f64();
  out.date = r.fixedString(16);
  out.magnetic_variation = r.f64();
  out.magnetic_variation_direction = r.ch();
  out.status = r.ch();
  out.mode = r.ch();

  return r.ok();
}

bool zda(const std::uint8_t* data, std::size_t size, ZdaSentence& out) {
  if (data == nullptr || size != payload_size::kZda) {
    return false;
  }

  ByteReader r(data, size);
  out.message_id = r.fixedString(6);
  out.utc_second = r.u32();
  out.day = r.u8();
  out.month = r.u8();
  out.year = r.u16();
  out.hour_offset_gmt = r.i8();
  out.minute_offset_gmt = r.u8();

  return r.ok();
}

bool imu(const std::uint8_t* data, std::size_t size, Imu& out) {
  if (data == nullptr || size != payload_size::kImu) {
    return false;
  }

  ByteReader r(data, size);
  out.orientation.x = r.f32();
  out.orientation.y = r.f32();
  out.orientation.z = r.f32();
  out.orientation.w = r.f32();
  out.angular_velocity.x = r.f32();
  out.angular_velocity.y = r.f32();
  out.angular_velocity.z = r.f32();
  out.linear_acceleration.x = r.f32();
  out.linear_acceleration.y = r.f32();
  out.linear_acceleration.z = r.f32();
  r.f32Array(out.orientation_covariance);
  r.f32Array(out.angular_velocity_covariance);
  r.f32Array(out.linear_acceleration_covariance);

  return r.ok();
}

bool diagnostics(const std::uint8_t* data, std::size_t size, Diagnostics& out) {
  if (data == nullptr || size != payload_size::kDiagnostics) {
    return false;
  }

  // The four address bytes appear on the wire in octet order.
  char address[16];
  std::snprintf(address, sizeof(address), "%u.%u.%u.%u", static_cast<unsigned>(data[0]),
                static_cast<unsigned>(data[1]), static_cast<unsigned>(data[2]),
                static_cast<unsigned>(data[3]));
  out.ip_address = address;

  ByteReader r(data, size);
  out.ip_address_raw = r.u32();
  out.port = r.u16();
  out.product_name = r.fixedString(8);
  out.software_major = r.u8();
  out.software_minor = r.u8();
  out.software_patch = r.u8();
  out.device_id = r.fixedString(8);
  out.device_status = r.u8();
  out.device_temperature = r.u32();
  out.cpu_usage = r.u8();
  out.elapsed_time = r.u64();
  out.odometry_state = r.u8();
  out.odometry_type = r.u8();
  out.gnss_state = r.u8();
  out.gnss_type = r.u8();

  return r.ok();
}

bool text(const std::uint8_t* data, std::size_t size, std::string& out) {
  if (size > kMaxTextSize) {
    return false;
  }
  if (size == 0) {
    out.clear();
    return true;
  }
  if (data == nullptr) {
    return false;
  }

  out.assign(reinterpret_cast<const char*>(data), size);
  // Strings are sent without a terminator, but tolerate padding.
  while (!out.empty() && (out.back() == '\0' || out.back() == '\n' || out.back() == '\r')) {
    out.pop_back();
  }
  return true;
}

}  // namespace decode
}  // namespace rsf
