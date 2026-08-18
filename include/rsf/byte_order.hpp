// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636).
//
// SPDX-License-Identifier: Apache-2.0
//
// Endian-agnostic primitive readers/writers.
//
// Every value is assembled byte by byte, so the code behaves identically on a
// little-endian host, a big-endian host and in a WebAssembly runtime. The
// compiler folds each of these down to a single load (plus a byte swap when the
// requested order differs from the host).

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace rsf {

enum class ByteOrder {
  kLittle,
  kBig,
};

inline const char* toString(ByteOrder order) {
  return order == ByteOrder::kLittle ? "little" : "big";
}

// ******************** Readers ********************

inline std::uint8_t readU8(const std::uint8_t* p) {
  return p[0];
}

inline std::int8_t readI8(const std::uint8_t* p) {
  return static_cast<std::int8_t>(p[0]);
}

inline std::uint16_t readU16(const std::uint8_t* p, ByteOrder order = ByteOrder::kLittle) {
  if (order == ByteOrder::kLittle) {
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(p[0]) |
                                      (static_cast<std::uint16_t>(p[1]) << 8));
  }
  return static_cast<std::uint16_t>(static_cast<std::uint16_t>(p[1]) |
                                    (static_cast<std::uint16_t>(p[0]) << 8));
}

inline std::uint32_t readU32(const std::uint8_t* p, ByteOrder order = ByteOrder::kLittle) {
  if (order == ByteOrder::kLittle) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
  }
  return static_cast<std::uint32_t>(p[3]) | (static_cast<std::uint32_t>(p[2]) << 8) |
         (static_cast<std::uint32_t>(p[1]) << 16) | (static_cast<std::uint32_t>(p[0]) << 24);
}

inline std::uint64_t readU64(const std::uint8_t* p, ByteOrder order = ByteOrder::kLittle) {
  if (order == ByteOrder::kLittle) {
    return static_cast<std::uint64_t>(readU32(p, order)) |
           (static_cast<std::uint64_t>(readU32(p + 4, order)) << 32);
  }
  return static_cast<std::uint64_t>(readU32(p + 4, order)) |
         (static_cast<std::uint64_t>(readU32(p, order)) << 32);
}

inline float readF32(const std::uint8_t* p, ByteOrder order = ByteOrder::kLittle) {
  const std::uint32_t bits = readU32(p, order);
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

inline double readF64(const std::uint8_t* p, ByteOrder order = ByteOrder::kLittle) {
  const std::uint64_t bits = readU64(p, order);
  double value = 0.0;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

// ******************** Writers ********************

inline void writeU8(std::uint8_t* p, std::uint8_t v) {
  p[0] = v;
}

inline void writeU16(std::uint8_t* p, std::uint16_t v, ByteOrder order = ByteOrder::kLittle) {
  if (order == ByteOrder::kLittle) {
    p[0] = static_cast<std::uint8_t>(v & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
  } else {
    p[0] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<std::uint8_t>(v & 0xFFu);
  }
}

inline void writeU32(std::uint8_t* p, std::uint32_t v, ByteOrder order = ByteOrder::kLittle) {
  if (order == ByteOrder::kLittle) {
    p[0] = static_cast<std::uint8_t>(v & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
  } else {
    p[0] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<std::uint8_t>(v & 0xFFu);
  }
}

inline void writeU64(std::uint8_t* p, std::uint64_t v, ByteOrder order = ByteOrder::kLittle) {
  if (order == ByteOrder::kLittle) {
    writeU32(p, static_cast<std::uint32_t>(v & 0xFFFFFFFFu), order);
    writeU32(p + 4, static_cast<std::uint32_t>(v >> 32), order);
  } else {
    writeU32(p, static_cast<std::uint32_t>(v >> 32), order);
    writeU32(p + 4, static_cast<std::uint32_t>(v & 0xFFFFFFFFu), order);
  }
}

inline void writeF32(std::uint8_t* p, float v, ByteOrder order = ByteOrder::kLittle) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  writeU32(p, bits, order);
}

inline void writeF64(std::uint8_t* p, double v, ByteOrder order = ByteOrder::kLittle) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  writeU64(p, bits, order);
}

// ******************** Cursor ********************

// Bounds-checked forward cursor over a payload buffer.
//
// A read that would run past the end of the buffer yields a zero value and
// latches the reader into a failed state, so a decoder can perform its whole
// sequence of reads and check ok() once at the end.
class ByteReader {
 public:
  ByteReader(const std::uint8_t* data, std::size_t size, ByteOrder order = ByteOrder::kLittle)
      : data_(data), size_(size), pos_(0), order_(order), ok_(data != nullptr || size == 0) {}

  bool ok() const { return ok_; }
  std::size_t position() const { return pos_; }
  std::size_t remaining() const { return pos_ <= size_ ? size_ - pos_ : 0; }

  std::uint8_t u8() { return read<std::uint8_t>(1, [&](const std::uint8_t* p) { return readU8(p); }); }
  std::int8_t i8() { return read<std::int8_t>(1, [&](const std::uint8_t* p) { return readI8(p); }); }

  std::uint16_t u16() {
    return read<std::uint16_t>(2, [&](const std::uint8_t* p) { return readU16(p, order_); });
  }

  std::uint32_t u32() {
    return read<std::uint32_t>(4, [&](const std::uint8_t* p) { return readU32(p, order_); });
  }

  std::uint64_t u64() {
    return read<std::uint64_t>(8, [&](const std::uint8_t* p) { return readU64(p, order_); });
  }

  float f32() {
    return read<float>(4, [&](const std::uint8_t* p) { return readF32(p, order_); });
  }

  double f64() {
    return read<double>(8, [&](const std::uint8_t* p) { return readF64(p, order_); });
  }

  char ch() { return static_cast<char>(u8()); }

  template <std::size_t N>
  void f32Array(std::array<float, N>& out) {
    for (std::size_t i = 0; i < N; ++i) {
      out[i] = f32();
    }
  }

  template <std::size_t N>
  void f64Array(std::array<double, N>& out) {
    for (std::size_t i = 0; i < N; ++i) {
      out[i] = f64();
    }
  }

  // Reads a fixed-width character field and strips trailing NUL / whitespace.
  // The protocol stores strings without a terminator, so the full field width is
  // always consumed regardless of the content length.
  std::string fixedString(std::size_t width) {
    if (!ok_ || remaining() < width) {
      ok_ = false;
      pos_ = size_;
      return std::string();
    }
    const char* begin = reinterpret_cast<const char*>(data_ + pos_);
    pos_ += width;
    std::size_t len = width;
    while (len > 0) {
      const char c = begin[len - 1];
      if (c != '\0' && c != ' ' && c != '\t' && c != '\r' && c != '\n') {
        break;
      }
      --len;
    }
    return std::string(begin, len);
  }

  void skip(std::size_t count) {
    if (!ok_ || remaining() < count) {
      ok_ = false;
      pos_ = size_;
      return;
    }
    pos_ += count;
  }

 private:
  template <typename T, typename Fn>
  T read(std::size_t width, Fn fn) {
    if (!ok_ || remaining() < width) {
      ok_ = false;
      pos_ = size_;
      return T{};
    }
    const T value = fn(data_ + pos_);
    pos_ += width;
    return value;
  }

  const std::uint8_t* data_;
  std::size_t size_;
  std::size_t pos_;
  ByteOrder order_;
  bool ok_;
};

// Appending counterpart of ByteReader, used to build payloads field by field.
// It grows the target buffer, so it cannot overflow and needs no error state.
class ByteWriter {
 public:
  explicit ByteWriter(std::vector<std::uint8_t>& buffer, ByteOrder order = ByteOrder::kLittle)
      : buffer_(buffer), order_(order) {}

  std::size_t size() const { return buffer_.size(); }

  void u8(std::uint8_t v) { buffer_.push_back(v); }
  void i8(std::int8_t v) { buffer_.push_back(static_cast<std::uint8_t>(v)); }
  void ch(char v) { buffer_.push_back(static_cast<std::uint8_t>(v)); }

  void u16(std::uint16_t v) { append(2, [&](std::uint8_t* p) { writeU16(p, v, order_); }); }
  void u32(std::uint32_t v) { append(4, [&](std::uint8_t* p) { writeU32(p, v, order_); }); }
  void u64(std::uint64_t v) { append(8, [&](std::uint8_t* p) { writeU64(p, v, order_); }); }
  void f32(float v) { append(4, [&](std::uint8_t* p) { writeF32(p, v, order_); }); }
  void f64(double v) { append(8, [&](std::uint8_t* p) { writeF64(p, v, order_); }); }

  void bytes(const void* data, std::size_t size) {
    const std::uint8_t* p = static_cast<const std::uint8_t*>(data);
    buffer_.insert(buffer_.end(), p, p + size);
  }

  void pad(std::size_t count) { buffer_.insert(buffer_.end(), count, 0); }

  // Writes exactly `width` bytes, truncating or zero padding as needed. The
  // protocol stores strings without a terminator inside a fixed field.
  void fixedString(const std::string& text, std::size_t width) {
    const std::size_t copied = text.size() < width ? text.size() : width;
    bytes(text.data(), copied);
    pad(width - copied);
  }

  template <std::size_t N>
  void f32Array(const std::array<float, N>& values) {
    for (float value : values) {
      f32(value);
    }
  }

  template <std::size_t N>
  void f64Array(const std::array<double, N>& values) {
    for (double value : values) {
      f64(value);
    }
  }

 private:
  template <typename Fn>
  void append(std::size_t width, Fn fn) {
    const std::size_t offset = buffer_.size();
    buffer_.resize(offset + width);
    fn(buffer_.data() + offset);
  }

  std::vector<std::uint8_t>& buffer_;
  ByteOrder order_;
};

}  // namespace rsf
