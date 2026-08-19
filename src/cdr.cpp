// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/cdr.hpp"

#include <cstring>

namespace rsf {
namespace {

// Encapsulation header of classic CDR, little-endian: CDR_LE followed by two
// option bytes that ROS 2 leaves at zero.
constexpr std::uint8_t kEncapsulation[4] = {0x00, 0x01, 0x00, 0x00};

}  // namespace

CdrWriter::CdrWriter(std::vector<std::uint8_t>& buffer) : buffer_(buffer) {
  buffer_.clear();
  buffer_.insert(buffer_.end(), kEncapsulation, kEncapsulation + sizeof(kEncapsulation));
  origin_ = buffer_.size();
}

void CdrWriter::align(std::size_t boundary) {
  const std::size_t offset = buffer_.size() - origin_;
  const std::size_t padding = (boundary - (offset % boundary)) % boundary;
  buffer_.insert(buffer_.end(), padding, 0);
}

void CdrWriter::raw(const void* data, std::size_t size) {
  const std::uint8_t* bytes = static_cast<const std::uint8_t*>(data);
  buffer_.insert(buffer_.end(), bytes, bytes + size);
}

void CdrWriter::boolean(bool value) {
  buffer_.push_back(value ? 1 : 0);
}

void CdrWriter::u8(std::uint8_t value) {
  buffer_.push_back(value);
}

void CdrWriter::i8(std::int8_t value) {
  buffer_.push_back(static_cast<std::uint8_t>(value));
}

void CdrWriter::u16(std::uint16_t value) {
  align(2);
  buffer_.push_back(static_cast<std::uint8_t>(value & 0xFF));
  buffer_.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFF));
}

void CdrWriter::i16(std::int16_t value) {
  u16(static_cast<std::uint16_t>(value));
}

void CdrWriter::u32(std::uint32_t value) {
  align(4);
  for (int shift = 0; shift < 32; shift += 8) {
    buffer_.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFF));
  }
}

void CdrWriter::i32(std::int32_t value) {
  u32(static_cast<std::uint32_t>(value));
}

void CdrWriter::u64(std::uint64_t value) {
  align(8);
  for (int shift = 0; shift < 64; shift += 8) {
    buffer_.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFF));
  }
}

void CdrWriter::i64(std::int64_t value) {
  u64(static_cast<std::uint64_t>(value));
}

void CdrWriter::f32(float value) {
  // Both ends of a bag are IEEE-754, so the bit pattern travels as it is.
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  u32(bits);
}

void CdrWriter::f64(double value) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  u64(bits);
}

void CdrWriter::string(const std::string& value) {
  u32(static_cast<std::uint32_t>(value.size() + 1));  // the NUL counts
  raw(value.data(), value.size());
  buffer_.push_back(0);
}

void CdrWriter::sequenceLength(std::size_t count) {
  u32(static_cast<std::uint32_t>(count));
}

void CdrWriter::byteArray(const std::uint8_t* data, std::size_t size) {
  if (data != nullptr && size > 0) {
    raw(data, size);
  }
}

void CdrWriter::f64Array(const double* values, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    f64(values[i]);
  }
}

void CdrWriter::f64ArrayFromFloat(const float* values, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    f64(static_cast<double>(values[i]));
  }
}

void CdrWriter::time(std::uint32_t sec, std::uint32_t nanosec) {
  // builtin_interfaces/Time declares seconds as int32; the protocol sends an
  // unsigned value, which stays in range until 2038 and wraps the same way a
  // ROS publisher would.
  i32(static_cast<std::int32_t>(sec));
  u32(nanosec);
}

}  // namespace rsf
