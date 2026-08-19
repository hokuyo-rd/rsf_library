// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
//
// SPDX-License-Identifier: Apache-2.0
//
// CDR serialisation, the wire format ROS 2 uses for message payloads.
//
// A recorded bag is only useful if the bytes in it are the same bytes a ROS 2
// publisher would have produced, so that `rosbag2_py` and
// `rclpy.serialization.deserialize_message()` can read them back. That is what
// this writer produces: classic CDR (XCDR1) in little-endian byte order, the
// representation selected by the `cdr` serialisation format of rosbag2.
//
// Two rules cover the whole format:
//
//   * every primitive is aligned to its own size, counted from the first byte
//     after the 4 byte encapsulation header;
//   * a string is a uint32 length that includes the terminating NUL, the
//     characters, then the NUL. A sequence is a uint32 count and the elements.
//
// Fixed size arrays (float64[9], float64[36]) carry no count.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rsf {

class CdrWriter {
 public:
  // Clears `buffer` and writes the encapsulation header for little-endian CDR.
  explicit CdrWriter(std::vector<std::uint8_t>& buffer);

  void boolean(bool value);
  void u8(std::uint8_t value);
  void i8(std::int8_t value);
  void u16(std::uint16_t value);
  void i16(std::int16_t value);
  void u32(std::uint32_t value);
  void i32(std::int32_t value);
  void u64(std::uint64_t value);
  void i64(std::int64_t value);
  void f32(float value);
  void f64(double value);

  void string(const std::string& value);

  // uint32 element count, written before the elements of a variable length
  // sequence. Fixed size arrays do not use it.
  void sequenceLength(std::size_t count);

  // Elements of a uint8[] sequence or array, which need no alignment.
  void byteArray(const std::uint8_t* data, std::size_t size);

  void f64Array(const double* values, std::size_t count);
  // Covariances are float in the sensor payloads and float64 in the ROS
  // messages, so the widening happens here rather than at every call site.
  void f64ArrayFromFloat(const float* values, std::size_t count);

  // builtin_interfaces/Time: int32 sec, uint32 nanosec.
  void time(std::uint32_t sec, std::uint32_t nanosec);

  std::size_t size() const { return buffer_.size(); }

 private:
  void align(std::size_t boundary);
  void raw(const void* data, std::size_t size);

  std::vector<std::uint8_t>& buffer_;
  // Index of the first byte after the encapsulation header. Alignment is
  // counted from here, not from the start of the buffer.
  std::size_t origin_ = 0;
};

}  // namespace rsf
