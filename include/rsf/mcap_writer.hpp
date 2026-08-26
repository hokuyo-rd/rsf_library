// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
//
// SPDX-License-Identifier: Apache-2.0
//
// Writer for the MCAP container format (https://mcap.dev), which is the
// storage format ROS 2 bags use from Iron onwards and an optional one in
// Humble (`--storage mcap`).
//
// The file this produces is a complete, self-describing MCAP. Nothing is ever
// compressed - that is what keeps the writer free of any external dependency -
// but there are two layouts, and they differ in whether the messages are
// indexed:
//
//   chunked (the default)              unchunked (setChunked(false))
//   ---------------------------------  ---------------------------------
//   magic, Header,                     magic, Header,
//   Schema*, Channel*,                 Schema*, Channel*, Message*,
//   (Chunk, MessageIndex*)*,
//   DataEnd,                           DataEnd,
//   Schema*, Channel*, ChunkIndex*,    Schema*, Channel*,
//   Statistics,                        Statistics,
//   SummaryOffset*, Footer, magic      SummaryOffset*, Footer, magic
//
// The index is what lets a reader find a message by time instead of scanning:
// rosbag2 asks for its messages in receive timestamp order and warns that it
// cannot ("attempted to read in receive timestamp order with no message index")
// when the bag has none, Foxglove needs it to scrub, and `ros2 bag play
// --start-offset` needs it to seek.
//
// The unchunked layout is what this writer produced before, and it buys
// crash resistance for it: messages go straight to the file, so every byte up
// to the point of failure is a valid record. A chunk, in contrast, is held in
// memory until it reaches kDefaultChunkSize, so a recording killed outright
// loses whatever had not been flushed. Both layouts are readable by any MCAP
// tool, and both carry the summary section that `ros2 bag info` reads to list
// topics and counts without scanning the whole file.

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

// A chunk is flushed once its records reach this size. Large enough that the
// per chunk index stays small next to the messages, small enough that a
// recording killed outright loses little.
constexpr std::uint64_t kDefaultChunkSize = 4 * 1024 * 1024;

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

  // Chooses the layout, before open(); ignored afterwards. Chunked output is
  // indexed and seekable, unchunked output survives a crash. `chunk_size` is
  // the threshold at which a chunk is flushed.
  void setChunked(bool chunked, std::uint64_t chunk_size = kDefaultChunkSize);
  bool chunked() const { return chunked_; }
  std::uint64_t chunkCount() const { return chunk_indexes_.size(); }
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
  // The buffered chunk counts too, or a size limit would only notice a
  // recording growing one chunk at a time.
  std::uint64_t bytesWritten() const { return offset_ + chunk_.size(); }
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

  // What the summary needs to know about one flushed chunk.
  struct ChunkIndex {
    std::uint64_t start_time = 0;
    std::uint64_t end_time = 0;
    std::uint64_t chunk_offset = 0;   // of the Chunk record, from the file start
    std::uint64_t chunk_length = 0;   // opcode and length prefix included
    std::uint64_t records_size = 0;   // the uncompressed records inside it
    std::uint64_t index_length = 0;   // the MessageIndex records following it
    // Channel id to the offset of that channel's MessageIndex record.
    std::vector<std::pair<std::uint16_t, std::uint64_t>> index_offsets;
  };

  bool writeRecord(std::uint8_t opcode, const std::vector<std::uint8_t>& body);
  bool writeRaw(const void* data, std::size_t size);
  void appendSchemaRecord(const Schema& schema, std::vector<std::uint8_t>& body) const;
  void appendChannelRecord(const Channel& channel, std::vector<std::uint8_t>& body) const;
  // Writes the buffered chunk and its MessageIndex records. A no-op when
  // nothing is buffered, so it is safe to call on close.
  bool flushChunk();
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

  bool chunked_ = true;
  std::uint64_t chunk_size_ = kDefaultChunkSize;
  // The records of the chunk being filled, already framed as MCAP records.
  std::vector<std::uint8_t> chunk_;
  std::uint64_t chunk_start_time_ = 0;
  std::uint64_t chunk_end_time_ = 0;
  // Per channel, the (log_time, offset into chunk_) pairs of its messages.
  std::vector<std::pair<std::uint16_t, std::vector<std::uint8_t>>> chunk_index_;
  std::vector<ChunkIndex> chunk_indexes_;
};

}  // namespace rsf
