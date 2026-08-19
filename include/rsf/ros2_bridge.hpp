// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
//
// SPDX-License-Identifier: Apache-2.0
//
// The sensor's payloads expressed as ROS 2 messages, without depending on ROS.
//
// Everything a recorded bag needs to look like it came from a ROS 2 node is
// here: the message type of each data type, the definition text that goes into
// the bag as its schema, the topic names and frame ids used by the rsf_node2
// driver, and the CDR encoders that turn a payload into the exact bytes a
// publisher of that message would have put on the wire.
//
// The mapping matches the ROS 2 node one for one, so a bag recorded by
// rsf_recorder and a bag recorded with `ros2 bag record` of the running node
// carry the same topics, types and frames.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rsf/types.hpp"

namespace rsf {
namespace ros2 {

// ******************** Type registry ********************

// e.g. "sensor_msgs/msg/Imu". Empty for a data type that has no mapping.
const char* typeName(DataType type);

// The concatenated message definition, which is what an MCAP schema with
// encoding "ros2msg" carries. Dependencies follow the top level definition,
// each after a separator line, as rosbag2 writes them.
const char* schemaText(DataType type);

// Topic published by the rsf_node2 driver for this data type.
const char* defaultTopic(DataType type);

// ******************** Frames ********************

// Defaults match config/rsf_node2.yaml of the ROS 2 package.
struct FrameIds {
  std::string odom = "rsf_odom";
  std::string utm = "rsf_utm/utm";
  std::string lidar = "rsf_hokuyo3d";
  std::string imu = "rsf_hokuyo3d_imu";
  std::string gnss = "rsf_gnss";
};

// The frame_id that belongs in this data type's header. Odometry is expressed
// in `odom` (or `utm` for kUtmOdom) and locates the LiDAR frame, which is what
// childFrame() returns.
const std::string& frameFor(DataType type, const FrameIds& frames);
const std::string& childFrame(DataType type, const FrameIds& frames);

// ******************** Encoders ********************

// Each writes one complete CDR message into `out`, replacing its contents.

void encodeOdometry(const Odometry& odometry, const std::string& frame_id,
                    const std::string& child_frame_id, std::vector<std::uint8_t>& out);
void encodePointCloud(const PointCloud& cloud, const std::string& frame_id,
                      std::vector<std::uint8_t>& out);
void encodeImu(const Imu& imu, const std::string& frame_id, std::vector<std::uint8_t>& out);
void encodeNavSatFix(const NavSatFix& fix, const std::string& frame_id,
                     std::vector<std::uint8_t>& out);
void encodeGga(const GgaSentence& gga, const std::string& frame_id,
               std::vector<std::uint8_t>& out);
void encodeRmc(const RmcSentence& rmc, const std::string& frame_id,
               std::vector<std::uint8_t>& out);
void encodeZda(const ZdaSentence& zda, const std::string& frame_id,
               std::vector<std::uint8_t>& out);
// std_msgs/String, used for the state and type texts.
void encodeString(const std::string& text, std::vector<std::uint8_t>& out);
void encodeDiagnostics(const Diagnostics& diagnostics, const std::string& status_name,
                       std::vector<std::uint8_t>& out);

// ******************** Point layout ********************

// Byte layout of one point inside PointCloud2::data, matching POINTXYZIT of
// section 3.8.2 and the layout the ROS 2 node publishes.
namespace point_layout {
constexpr std::uint32_t kOffsetX = 0;
constexpr std::uint32_t kOffsetY = 4;
constexpr std::uint32_t kOffsetZ = 8;
constexpr std::uint32_t kOffsetIntensity = 12;
constexpr std::uint32_t kOffsetSec = 16;
constexpr std::uint32_t kOffsetNsec = 20;
constexpr std::uint32_t kPointStep = 24;
}  // namespace point_layout

}  // namespace ros2
}  // namespace rsf
