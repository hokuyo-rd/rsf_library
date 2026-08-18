// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 3.8.
//
// SPDX-License-Identifier: Apache-2.0
//
// Payload decoders. Every function validates the payload length before reading
// and returns false instead of throwing, so a malformed frame costs one dropped
// message rather than the stream.
//
// Decoding is field by field rather than a memcpy onto a packed struct: it does
// not rely on the host being little-endian or on the compiler honouring the
// packing pragma, which matters for the WebAssembly and MSVC builds.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "rsf/types.hpp"

namespace rsf {
namespace decode {

// Section 3.8.1, used for kUtmOdom, kLioOdom and kSwitchOdom.
bool odometry(const std::uint8_t* data, std::size_t size, Odometry& out);

// Section 3.8.2.
//
// The specification defines the payload as exactly 24 * N bytes with no header,
// while the legacy firmware prefixes the array with a Uint32 point count. Both
// are accepted: the two encodings never produce the same payload length, so the
// form in use is determined unambiguously from the size alone.
bool pointCloud(const std::uint8_t* data, std::size_t size, PointCloud& out);

// Section 3.8.3, used for kFix and kSwitchFix.
bool navSatFix(const std::uint8_t* data, std::size_t size, NavSatFix& out);

// Section 3.8.4.
bool gga(const std::uint8_t* data, std::size_t size, GgaSentence& out);

// Section 3.8.5.
bool rmc(const std::uint8_t* data, std::size_t size, RmcSentence& out);

// Section 3.8.6.
bool zda(const std::uint8_t* data, std::size_t size, ZdaSentence& out);

// Section 3.8.7.
bool imu(const std::uint8_t* data, std::size_t size, Imu& out);

// Section 3.8.10.
bool diagnostics(const std::uint8_t* data, std::size_t size, Diagnostics& out);

// Sections 3.8.8 and 3.8.9, and the text carried by WARN messages. The protocol
// stores strings without a terminator.
bool text(const std::uint8_t* data, std::size_t size, std::string& out);

// Upper bound accepted by text(), guarding against a corrupt length field
// turning into a huge allocation.
constexpr std::size_t kMaxTextSize = 64 * 1024;

}  // namespace decode
}  // namespace rsf
