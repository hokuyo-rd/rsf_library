// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 3.7.
//
// SPDX-License-Identifier: Apache-2.0
//
// CRC-16/CCITT-FALSE as specified for the RSF message trailer:
//   polynomial 0x1021, seed 0xFFFF, no input/output reflection, final XOR 0x0000.
//
// The implementation is table driven because a full point cloud payload can
// reach several megabytes at 20 Hz, where a bitwise loop would dominate the
// receive path.

#pragma once

#include <cstddef>
#include <cstdint>

namespace rsf {
namespace detail {

struct Crc16Table {
  std::uint16_t value[256];

  constexpr Crc16Table() : value() {
    for (int i = 0; i < 256; ++i) {
      std::uint16_t crc = static_cast<std::uint16_t>(i << 8);
      for (int bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x8000u) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021u)
                              : static_cast<std::uint16_t>(crc << 1);
      }
      value[i] = crc;
    }
  }
};

inline constexpr Crc16Table kCrc16Table{};

}  // namespace detail

constexpr std::uint16_t kCrcSeed = 0xFFFFu;

// Computes (or continues, by passing a previous result as `seed`) the CRC over
// `size` bytes starting at `data`.
inline std::uint16_t crc16Ccitt(const std::uint8_t* data, std::size_t size,
                                std::uint16_t seed = kCrcSeed) {
  std::uint16_t crc = seed;
  for (std::size_t i = 0; i < size; ++i) {
    const std::uint8_t index = static_cast<std::uint8_t>((crc >> 8) ^ data[i]);
    crc = static_cast<std::uint16_t>((crc << 8) ^ detail::kCrc16Table.value[index]);
  }
  return crc;
}

}  // namespace rsf
