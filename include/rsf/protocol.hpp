// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 3.
//
// SPDX-License-Identifier: Apache-2.0
//
// Wire format constants, message/command/data enumerations, header codec and
// command frame builder.
//
// Message layout (both directions):
//
//   offset  size  field
//   0       2     head      'S','P'
//   2       1     message   MessageType
//   3       1     subtype   CommandType (user -> sensor) or DataType (sensor -> user)
//   4       4     sec       UNIX time, seconds
//   8       4     nsec      UNIX time, nanoseconds
//   12      4     sequence  per data type transmission counter
//   16      4     length    message length
//   20      ...   payload   only present on DATA messages
//   ...     2     crc       CRC-16/CCITT over header + payload

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "rsf/byte_order.hpp"
#include "rsf/time.hpp"

namespace rsf {

// ******************** Constants ********************

constexpr std::uint8_t kSyncByte0 = 'S';
constexpr std::uint8_t kSyncByte1 = 'P';
constexpr std::size_t kHeaderSize = 20;
constexpr std::size_t kCrcSize = 2;
constexpr std::size_t kMinFrameSize = kHeaderSize + kCrcSize;

constexpr const char* kDefaultHost = "192.168.0.100";
constexpr std::uint16_t kDefaultPort = 10940;

// ******************** Enumerations ********************

enum class MessageType : std::uint8_t {
  kAck = 1,   // sensor -> user, command accepted
  kCmd = 2,   // user -> sensor
  kData = 3,  // sensor -> user, streaming payload
  kWarn = 4,  // sensor -> user, e.g. an undefined command type was sent
};

enum class CommandType : std::uint8_t {
  kStartStreaming = 1,  // connected              -> basic data streaming
  kStopStreaming = 2,   // basic data streaming   -> connected
  kStartRsf = 3,        // basic data streaming   -> position estimation streaming
  kStopRsf = 4,         // position estimation    -> basic data streaming
  kResetRsf = 5,        // re-initialise position estimation, state unchanged

  // Not part of C-42-04636; accepted by some firmware builds and kept here so
  // an application can reach it without redefining the enumeration.
  kSetIpAddress = 6,
};

enum class DataType : std::uint8_t {
  kFix = 1,                // GNSS derived latitude/longitude
  kGga = 2,                // NMEA0183 GGA
  kRmc = 3,                // NMEA0183 RMC
  kZda = 4,                // NMEA0183 ZDA
  kHokuyoCloud2 = 5,       // 3D-LiDAR point cloud
  kImu = 6,                // IMU
  kLioOdom = 7,            // LIO odometry
  kSwitchFix = 8,          // latitude/longitude after RSF processing
  kUtmOdom = 9,            // pose in the UTM frame after RSF processing
  kSwitchOdom = 10,        // pose in the odometry frame after RSF processing
  kSwitchOdomState = 11,   // stability of kSwitchOdom, as text
  kSwitchOdomType = 12,    // GNSS/LIO selection of kSwitchOdom, as text
  kSwitchFixState = 13,    // stability of kSwitchFix, as text
  kSwitchFixType = 14,     // GNSS/LIO selection of kSwitchFix, as text
  kDiagnosticsArray = 15,  // sensor health
};

constexpr std::uint8_t kMinDataType = 1;
constexpr std::uint8_t kMaxDataType = 15;

const char* toString(MessageType type);
const char* toString(CommandType type);
const char* toString(DataType type);

bool isKnownMessageType(std::uint8_t value);
bool isKnownDataType(std::uint8_t value);

// ******************** Payload sizes ********************

namespace payload_size {

constexpr std::size_t kOdometry = 340;    // section 3.8.1
constexpr std::size_t kPoint = 24;        // section 3.8.2, POINTXYZIT
constexpr std::size_t kNavSatFix = 100;   // section 3.8.3
constexpr std::size_t kGga = 66;          // section 3.8.4
constexpr std::size_t kRmc = 75;          // section 3.8.5
constexpr std::size_t kZda = 16;          // section 3.8.6
constexpr std::size_t kImu = 148;         // section 3.8.7
constexpr std::size_t kDiagnostics = 43;  // section 3.8.10

}  // namespace payload_size

// Returns the fixed payload size of a data type, or 0 when the payload is
// variable length (point clouds and the state/type strings).
std::size_t expectedPayloadSize(DataType type);

// Sanity check used both by the decoders and by the frame layout resolver.
// Variable length types accept any size that can be decoded at all.
bool isPlausiblePayloadSize(DataType type, std::size_t size);

// ******************** Frame layout ********************

// C-42-04636 section 3.1 states that "message length" excludes the CRC, while
// the previously shipped SPEL firmware counts the CRC in that field. Both
// dialects are otherwise identical, so the layout is expressed as data instead
// of being hard coded, and FrameParser can resolve it from the wire.
enum class LengthConvention {
  kExcludesCrc,  // length == kHeaderSize + payload            (per specification)
  kIncludesCrc,  // length == kHeaderSize + payload + kCrcSize (legacy firmware)
};

const char* toString(LengthConvention convention);

// Section 3.1 specifies little-endian for all multi-byte integers, whereas the
// legacy firmware puts the header integers on the wire in network byte order.
// `header_order` covers sec/nsec/sequence/length; the two sync bytes are always
// the characters 'S','P' and the payload is always little-endian (section 3.8).
struct FrameLayout {
  ByteOrder header_order = ByteOrder::kLittle;
  ByteOrder crc_order = ByteOrder::kBig;
  LengthConvention length_convention = LengthConvention::kExcludesCrc;
};

bool operator==(const FrameLayout& a, const FrameLayout& b);
bool operator!=(const FrameLayout& a, const FrameLayout& b);

std::string toString(const FrameLayout& layout);

// The layout described by C-42-04636.
FrameLayout specificationLayout();

// The layout used by the legacy SPEL firmware and by the original
// hokuyo_spel_master driver.
FrameLayout legacyLayout();

// All eight combinations, ordered so that `preferred`, the specification layout
// and the legacy layout are tried first. Used for auto detection on receive and
// for probing on transmit.
std::vector<FrameLayout> candidateLayouts(const FrameLayout& preferred);

// ******************** Header codec ********************

struct MessageHeader {
  MessageType message_type = MessageType::kData;
  std::uint8_t sub_type = 0;
  Timestamp stamp;
  std::uint32_t sequence = 0;
  std::uint32_t length = 0;

  // Meaningful when message_type == kData.
  DataType dataType() const { return static_cast<DataType>(sub_type); }
  // Meaningful when message_type == kCmd.
  CommandType commandType() const { return static_cast<CommandType>(sub_type); }
};

// Decodes the fixed 20 byte header. `data` must hold at least kHeaderSize bytes.
// Returns false when the sync bytes do not match.
bool decodeHeader(const std::uint8_t* data, const FrameLayout& layout, MessageHeader& out);

// Serialises a complete frame (header + payload + CRC) into `out`, replacing any
// previous content. Commands carry no payload in the specification, but a
// payload may be supplied for vendor extensions such as kSetIpAddress.
void encodeFrame(MessageType message_type, std::uint8_t sub_type, const Timestamp& stamp,
                 std::uint32_t sequence, const std::uint8_t* payload, std::size_t payload_size,
                 const FrameLayout& layout, std::vector<std::uint8_t>& out);

inline void encodeCommand(CommandType command, const Timestamp& stamp, std::uint32_t sequence,
                          const FrameLayout& layout, std::vector<std::uint8_t>& out) {
  encodeFrame(MessageType::kCmd, static_cast<std::uint8_t>(command), stamp, sequence, nullptr, 0,
              layout, out);
}

}  // namespace rsf
