// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636).
//
// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace rsf {

constexpr int kVersionMajor = 0;
constexpr int kVersionMinor = 1;
constexpr int kVersionPatch = 0;

inline const char* versionString() {
  return "0.1.0";
}

}  // namespace rsf
