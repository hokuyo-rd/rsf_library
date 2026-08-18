// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 3.5.1.
//
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <cstdint>

namespace rsf {

// UNIX time as carried by the protocol: a 4 byte seconds part and a 4 byte
// nanoseconds part, counted from 1970-01-01 00:00:00 UTC.
struct Timestamp {
  std::uint32_t sec = 0;
  std::uint32_t nsec = 0;

  static constexpr std::uint64_t kNanosPerSecond = 1000000000ULL;

  std::uint64_t toNanoseconds() const {
    return static_cast<std::uint64_t>(sec) * kNanosPerSecond + static_cast<std::uint64_t>(nsec);
  }

  double toSeconds() const {
    return static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  }

  static Timestamp fromNanoseconds(std::uint64_t nanoseconds) {
    Timestamp t;
    t.sec = static_cast<std::uint32_t>(nanoseconds / kNanosPerSecond);
    t.nsec = static_cast<std::uint32_t>(nanoseconds % kNanosPerSecond);
    return t;
  }

  static Timestamp now() {
    const auto since_epoch = std::chrono::system_clock::now().time_since_epoch();
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(since_epoch).count();
    return fromNanoseconds(static_cast<std::uint64_t>(ns));
  }

  bool isZero() const { return sec == 0 && nsec == 0; }
};

inline bool operator==(const Timestamp& a, const Timestamp& b) {
  return a.sec == b.sec && a.nsec == b.nsec;
}

inline bool operator!=(const Timestamp& a, const Timestamp& b) {
  return !(a == b);
}

inline bool operator<(const Timestamp& a, const Timestamp& b) {
  return a.toNanoseconds() < b.toNanoseconds();
}

}  // namespace rsf
