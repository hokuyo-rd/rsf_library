// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
//
// SPDX-License-Identifier: Apache-2.0
//
// Writer for the MCAP container format (https://mcap.dev), which is the
// storage format ROS 2 bags use from Iron onwards and an optional one in
// Humble (`--storage mcap`).
//
// The file this produces is a complete, self-describing MCAP:
//
//   magic, Header,
//   Schema*, Channel*, Message*,          <- the data section
//   DataEnd,
//   Schema*, Channel*, Statistics,        <- the summary section
//   SummaryOffset*, Footer, magic
//
// Messages are written uncompressed and unchunked, which keeps the writer free
// of any compression dependency and lets a recording survive a crash: every
// byte up to the point of failure is a valid record, and the mcap tooling can
// recover such a file. The summary section is what `ros2 bag info` and Foxglove
// read to list topics and counts without scanning the whole file.

#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace rsf {

// Well known values for McapWriter::open() and addChannel().
constexpr const char* kMcapProfileRos2 = "ros2";
constexpr const char* kMcapEncodingRos2Msg = "ros2msg";
constexpr const char* kMcapEncodingCdr = "cdr";

class McapWriter {
 public:
  McapWriter() = default;
  ~McapWriter();

  McapWriter(const McapWriter&) = delete;
  McapWriter& operator=(const McapWriter&) = delete;

  // Creates the file and writes the magic and Header records. `profile` is
  // "ros2" for a bag that ROS 2 tooling should understand.
  bool open(const std::string& path, const std::string& profile, const std::string& library,
            std::string& error);
  bool isOpen() const { return file_ != nullptr; }
  const std::string& path() const { return path_; }

  // Registers a message definition. Returns the schema id, or 0 on failure.
  std::uint16_t addSchema(const std::string& name, const std::string& encoding,
                          const std::string& data);

  // Registers a topic. Returns the channel id, or 0 on failure. Ids start at 1
  // so that 0 can mean "not registered".
  std::uint16_t addChannel(const std::string& topic, std::uint16_t schema_id,
                           const std::string& message_encoding,
                           const std::vector<std::pair<std::string, std::string>>& metadata = {});

  // One message on a channel. `log_time` and `publish_time` are nanoseconds
  // since the UNIX epoch; a bag player uses log_time.
  bool write(std::uint16_t channel_id, std::uint32_t sequence, std::uint64_t log_time,
             std::uint64_t publish_time, const std::uint8_t* data, std::size_t size);

  // Writes the summary section and closes the file. Safe to call twice.
  bool close();

  std::uint64_t messageCount() const { return message_count_; }
  std::uint64_t messageCountFor(std::uint16_t channel_id) const;
  std::uint64_t bytesWritten() const { return offset_; }
  // Nanoseconds since the epoch, over the messages written so far.
  std::uint64_t startTime() const { return message_count_ > 0 ? start_time_ : 0; }
  std::uint64_t endTime() const { return end_time_; }
  const std::string& lastError() const { return last_error_; }

 private:
  struct Schema {
    std::uint16_t id = 0;
    std::string name;
    std::string encoding;
    std::string data;
  };

  struct Channel {
    std::uint16_t id = 0;
    std::uint16_t schema_id = 0;
    std::string topic;
    std::string message_encoding;
    std::vector<std::pair<std::string, std::string>> metadata;
    std::uint64_t message_count = 0;
  };

  bool writeRecord(std::uint8_t opcode, const std::vector<std::uint8_t>& body);
  bool writeRaw(const void* data, std::size_t size);
  void appendSchemaRecord(const Schema& schema, std::vector<std::uint8_t>& body) const;
  void appendChannelRecord(const Channel& channel, std::vector<std::uint8_t>& body) const;
  bool writeSummary();

  std::FILE* file_ = nullptr;
  std::string path_;
  std::string last_error_;
  std::uint64_t offset_ = 0;  // bytes written so far, used for the summary offsets

  std::vector<Schema> schemas_;
  std::vector<Channel> channels_;

  std::uint64_t message_count_ = 0;
  std::uint64_t start_time_ = 0;
  std::uint64_t end_time_ = 0;
};

}  // namespace rsf
