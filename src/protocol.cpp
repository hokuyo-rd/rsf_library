// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/protocol.hpp"

#include <algorithm>

#include "rsf/crc.hpp"

namespace rsf {

// ******************** Enumeration names ********************

const char* toString(MessageType type) {
  switch (type) {
    case MessageType::kAck:
      return "ACK";
    case MessageType::kCmd:
      return "CMD";
    case MessageType::kData:
      return "DATA";
    case MessageType::kWarn:
      return "WARN";
  }
  return "UNKNOWN";
}

const char* toString(CommandType type) {
  switch (type) {
    case CommandType::kStartStreaming:
      return "START_STREAMING";
    case CommandType::kStopStreaming:
      return "STOP_STREAMING";
    case CommandType::kStartRsf:
      return "START_RSF";
    case CommandType::kStopRsf:
      return "STOP_RSF";
    case CommandType::kResetRsf:
      return "RESET_RSF";
    case CommandType::kSetIpAddress:
      return "SET_IP_ADDRESS";
  }
  return "UNKNOWN";
}

const char* toString(DataType type) {
  switch (type) {
    case DataType::kFix:
      return "FIX";
    case DataType::kGga:
      return "GGA";
    case DataType::kRmc:
      return "RMC";
    case DataType::kZda:
      return "ZDA";
    case DataType::kHokuyoCloud2:
      return "HOKUYO_CLOUD2";
    case DataType::kImu:
      return "IMU";
    case DataType::kLioOdom:
      return "LIO_ODOM";
    case DataType::kSwitchFix:
      return "SWITCH_FIX";
    case DataType::kUtmOdom:
      return "UTM_ODOM";
    case DataType::kSwitchOdom:
      return "SWITCH_ODOM";
    case DataType::kSwitchOdomState:
      return "SWITCH_ODOM_STATE";
    case DataType::kSwitchOdomType:
      return "SWITCH_ODOM_TYPE";
    case DataType::kSwitchFixState:
      return "SWITCH_FIX_STATE";
    case DataType::kSwitchFixType:
      return "SWITCH_FIX_TYPE";
    case DataType::kDiagnosticsArray:
      return "DIAGNOSTICS_ARRAY";
  }
  return "UNKNOWN";
}

bool isKnownMessageType(std::uint8_t value) {
  return value >= static_cast<std::uint8_t>(MessageType::kAck) &&
         value <= static_cast<std::uint8_t>(MessageType::kWarn);
}

bool isKnownDataType(std::uint8_t value) {
  return value >= kMinDataType && value <= kMaxDataType;
}

const char* toString(LengthConvention convention) {
  return convention == LengthConvention::kExcludesCrc ? "excludes-crc" : "includes-crc";
}

// ******************** Payload sizes ********************

std::size_t expectedPayloadSize(DataType type) {
  switch (type) {
    case DataType::kFix:
    case DataType::kSwitchFix:
      return payload_size::kNavSatFix;
    case DataType::kGga:
      return payload_size::kGga;
    case DataType::kRmc:
      return payload_size::kRmc;
    case DataType::kZda:
      return payload_size::kZda;
    case DataType::kImu:
      return payload_size::kImu;
    case DataType::kLioOdom:
    case DataType::kUtmOdom:
    case DataType::kSwitchOdom:
      return payload_size::kOdometry;
    case DataType::kDiagnosticsArray:
      return payload_size::kDiagnostics;
    case DataType::kHokuyoCloud2:
    case DataType::kSwitchOdomState:
    case DataType::kSwitchOdomType:
    case DataType::kSwitchFixState:
    case DataType::kSwitchFixType:
      return 0;  // variable length
  }
  return 0;
}

bool isPlausiblePayloadSize(DataType type, std::size_t size) {
  const std::size_t expected = expectedPayloadSize(type);
  if (expected != 0) {
    return size == expected;
  }

  if (type == DataType::kHokuyoCloud2) {
    // Either a bare POINTXYZIT array, or the legacy Uint32 count followed by
    // one. The two forms cannot collide: 4 + 24k is never a multiple of 24.
    if (size % payload_size::kPoint == 0) {
      return true;
    }
    return size >= sizeof(std::uint32_t) &&
           (size - sizeof(std::uint32_t)) % payload_size::kPoint == 0;
  }

  // State and type strings: any non-empty ASCII run of a sane length.
  return size > 0 && size <= 256;
}

// ******************** Frame layout ********************

bool operator==(const FrameLayout& a, const FrameLayout& b) {
  return a.header_order == b.header_order && a.crc_order == b.crc_order &&
         a.length_convention == b.length_convention;
}

bool operator!=(const FrameLayout& a, const FrameLayout& b) {
  return !(a == b);
}

std::string toString(const FrameLayout& layout) {
  std::string text = "header=";
  text += toString(layout.header_order);
  text += " crc=";
  text += toString(layout.crc_order);
  text += " length=";
  text += toString(layout.length_convention);
  return text;
}

FrameLayout specificationLayout() {
  FrameLayout layout;
  layout.header_order = ByteOrder::kLittle;
  layout.crc_order = ByteOrder::kBig;
  layout.length_convention = LengthConvention::kExcludesCrc;
  return layout;
}

FrameLayout legacyLayout() {
  FrameLayout layout;
  layout.header_order = ByteOrder::kBig;
  layout.crc_order = ByteOrder::kBig;
  layout.length_convention = LengthConvention::kIncludesCrc;
  return layout;
}

std::vector<FrameLayout> candidateLayouts(const FrameLayout& preferred) {
  std::vector<FrameLayout> all;
  all.reserve(8);
  all.push_back(preferred);
  all.push_back(specificationLayout());
  all.push_back(legacyLayout());

  const ByteOrder orders[] = {ByteOrder::kLittle, ByteOrder::kBig};
  const LengthConvention conventions[] = {LengthConvention::kExcludesCrc,
                                          LengthConvention::kIncludesCrc};
  for (ByteOrder header_order : orders) {
    for (ByteOrder crc_order : orders) {
      for (LengthConvention convention : conventions) {
        FrameLayout layout;
        layout.header_order = header_order;
        layout.crc_order = crc_order;
        layout.length_convention = convention;
        all.push_back(layout);
      }
    }
  }

  std::vector<FrameLayout> unique;
  unique.reserve(all.size());
  for (const FrameLayout& layout : all) {
    if (std::find(unique.begin(), unique.end(), layout) == unique.end()) {
      unique.push_back(layout);
    }
  }
  return unique;
}

// ******************** Header codec ********************

bool decodeHeader(const std::uint8_t* data, const FrameLayout& layout, MessageHeader& out) {
  if (data == nullptr || data[0] != kSyncByte0 || data[1] != kSyncByte1) {
    return false;
  }

  out.message_type = static_cast<MessageType>(data[2]);
  out.sub_type = data[3];
  out.stamp.sec = readU32(data + 4, layout.header_order);
  out.stamp.nsec = readU32(data + 8, layout.header_order);
  out.sequence = readU32(data + 12, layout.header_order);
  out.length = readU32(data + 16, layout.header_order);
  return true;
}

void encodeFrame(MessageType message_type, std::uint8_t sub_type, const Timestamp& stamp,
                 std::uint32_t sequence, const std::uint8_t* payload, std::size_t payload_size,
                 const FrameLayout& layout, std::vector<std::uint8_t>& out) {
  if (payload == nullptr) {
    payload_size = 0;
  }

  out.assign(kHeaderSize + payload_size + kCrcSize, 0);

  const std::uint32_t length = static_cast<std::uint32_t>(
      layout.length_convention == LengthConvention::kExcludesCrc
          ? kHeaderSize + payload_size
          : kHeaderSize + payload_size + kCrcSize);

  std::uint8_t* p = out.data();
  p[0] = kSyncByte0;
  p[1] = kSyncByte1;
  p[2] = static_cast<std::uint8_t>(message_type);
  p[3] = sub_type;
  writeU32(p + 4, stamp.sec, layout.header_order);
  writeU32(p + 8, stamp.nsec, layout.header_order);
  writeU32(p + 12, sequence, layout.header_order);
  writeU32(p + 16, length, layout.header_order);

  if (payload_size > 0) {
    std::copy(payload, payload + payload_size, p + kHeaderSize);
  }

  const std::uint16_t crc = crc16Ccitt(p, kHeaderSize + payload_size);
  writeU16(p + kHeaderSize + payload_size, crc, layout.crc_order);
}

}  // namespace rsf
