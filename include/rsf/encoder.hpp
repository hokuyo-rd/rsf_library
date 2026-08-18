// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 3.8.
//
// SPDX-License-Identifier: Apache-2.0
//
// Payload encoders, the exact counterpart of the decoders in decoder.hpp:
// `decode::x(encode::x(value))` returns the original value.
//
// The sensor is the only thing that produces these payloads in normal
// operation, so this header exists for the cases where a program has to stand
// in for one: the mock sensor in examples/, unit tests, replaying a capture,
// or a simulator feeding a viewer while no hardware is connected.
//
// Every function replaces the contents of `out` and writes the exact number of
// bytes the specification defines for that data type.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "rsf/types.hpp"

namespace rsf {
namespace encode {

// Section 3.8.1, 340 bytes. Used for kUtmOdom, kLioOdom and kSwitchOdom.
void odometry(const Odometry& value, std::vector<std::uint8_t>& out);

// Section 3.8.2, 24 bytes per point. Writes the bare POINTXYZIT array defined
// by the specification, without the point count that the legacy firmware
// prefixes; decode::pointCloud() reads either form.
void pointCloud(const PointCloud& value, std::vector<std::uint8_t>& out);

// Section 3.8.3, 100 bytes. Used for kFix and kSwitchFix.
void navSatFix(const NavSatFix& value, std::vector<std::uint8_t>& out);

// Section 3.8.4, 66 bytes.
void gga(const GgaSentence& value, std::vector<std::uint8_t>& out);

// Section 3.8.5, 75 bytes.
void rmc(const RmcSentence& value, std::vector<std::uint8_t>& out);

// Section 3.8.6, 16 bytes.
void zda(const ZdaSentence& value, std::vector<std::uint8_t>& out);

// Section 3.8.7, 148 bytes.
void imu(const Imu& value, std::vector<std::uint8_t>& out);

// Section 3.8.10, 43 bytes. Diagnostics::ip_address_raw and ::port are written
// as transmitted; Diagnostics::ip_address is ignored.
void diagnostics(const Diagnostics& value, std::vector<std::uint8_t>& out);

// Sections 3.8.8 and 3.8.9. Strings are stored without a terminator.
void text(const std::string& value, std::vector<std::uint8_t>& out);

}  // namespace encode
}  // namespace rsf
