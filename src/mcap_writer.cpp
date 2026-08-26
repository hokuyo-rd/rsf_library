// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/mcap_writer.hpp"

#include <cstring>
#include <limits>

namespace rsf {
namespace {

// "\x89MCAP0\r\n", opening and closing every file.
constexpr std::uint8_t kMagic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};

// Record opcodes of the MCAP specification.
constexpr std::uint8_t kOpHeader = 0x01;
constexpr std::uint8_t kOpFooter = 0x02;
constexpr std::uint8_t kOpSchema = 0x03;
constexpr std::uint8_t kOpChannel = 0x04;
constexpr std::uint8_t kOpMessage = 0x05;
constexpr std::uint8_t kOpChunk = 0x06;
constexpr std::uint8_t kOpMessageIndex = 0x07;
constexpr std::uint8_t kOpChunkIndex = 0x08;
constexpr std::uint8_t kOpStatistics = 0x0B;
constexpr std::uint8_t kOpSummaryOffset = 0x0E;
constexpr std::uint8_t kOpDataEnd = 0x0F;

// Every integer in an MCAP record is little-endian.
void putU16(std::vector<std::uint8_t>& out, std::uint16_t value) {
  out.push_back(static_cast<std::uint8_t>(value & 0xFF));
  out.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFF));
}

void putU32(std::vector<std::uint8_t>& out, std::uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8) {
    out.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFF));
  }
}

void putU64(std::vector<std::uint8_t>& out, std::uint64_t value) {
  for (int shift = 0; shift < 64; shift += 8) {
    out.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFF));
  }
}

// MCAP strings are a uint32 byte count followed by UTF-8, with no terminator.
void putString(std::vector<std::uint8_t>& out, const std::string& value) {
  putU32(out, static_cast<std::uint32_t>(value.size()));
  out.insert(out.end(), value.begin(), value.end());
}

void putBytes(std::vector<std::uint8_t>& out, const std::string& value) {
  putU32(out, static_cast<std::uint32_t>(value.size()));
  out.insert(out.end(), value.begin(), value.end());
}

// A record framed into a buffer rather than onto the file, which is how the
// records inside a chunk are built.
void appendRecord(std::vector<std::uint8_t>& out, std::uint8_t opcode,
                  const std::vector<std::uint8_t>& body) {
  out.push_back(opcode);
  putU64(out, static_cast<std::uint64_t>(body.size()));
  out.insert(out.end(), body.begin(), body.end());
}

}  // namespace

McapWriter::~McapWriter() {
  close();
}

void McapWriter::setChunked(bool chunked, std::uint64_t chunk_size) {
  if (file_ != nullptr) {
    return;  // the layout is fixed once the file exists
  }
  chunked_ = chunked;
  chunk_size_ = chunk_size > 0 ? chunk_size : kDefaultChunkSize;
}

bool McapWriter::open(const std::string& path, const std::string& profile,
                      const std::string& library, std::string& error) {
  close();

  file_ = std::fopen(path.c_str(), "wb");
  if (file_ == nullptr) {
    error = "could not create " + path;
    last_error_ = error;
    return false;
  }
  path_ = path;
  offset_ = 0;
  schemas_.clear();
  channels_.clear();
  message_count_ = 0;
  start_time_ = 0;
  end_time_ = 0;
  chunk_.clear();
  chunk_index_.clear();
  chunk_indexes_.clear();
  chunk_start_time_ = 0;
  chunk_end_time_ = 0;

  if (!writeRaw(kMagic, sizeof(kMagic))) {
    error = last_error_;
    return false;
  }

  std::vector<std::uint8_t> body;
  putString(body, profile);
  putString(body, library);
  if (!writeRecord(kOpHeader, body)) {
    error = last_error_;
    return false;
  }
  return true;
}

bool McapWriter::writeRaw(const void* data, std::size_t size) {
  if (file_ == nullptr) {
    last_error_ = "the file is not open";
    return false;
  }
  if (size == 0) {
    return true;
  }
  if (std::fwrite(data, 1, size, file_) != size) {
    last_error_ = "write failed on " + path_;
    return false;
  }
  offset_ += size;
  return true;
}

bool McapWriter::writeRecord(std::uint8_t opcode, const std::vector<std::uint8_t>& body) {
  std::uint8_t prefix[9];
  prefix[0] = opcode;
  const std::uint64_t length = static_cast<std::uint64_t>(body.size());
  for (int i = 0; i < 8; ++i) {
    prefix[1 + i] = static_cast<std::uint8_t>((length >> (i * 8)) & 0xFF);
  }
  if (!writeRaw(prefix, sizeof(prefix))) {
    return false;
  }
  return writeRaw(body.data(), body.size());
}

void McapWriter::appendSchemaRecord(const Schema& schema, std::vector<std::uint8_t>& body) const {
  putU16(body, schema.id);
  putString(body, schema.name);
  putString(body, schema.encoding);
  putBytes(body, schema.data);
}

void McapWriter::appendChannelRecord(const Channel& channel,
                                     std::vector<std::uint8_t>& body) const {
  putU16(body, channel.id);
  putU16(body, channel.schema_id);
  putString(body, channel.topic);
  putString(body, channel.message_encoding);

  // The metadata map is a uint32 byte length followed by the key/value pairs.
  std::vector<std::uint8_t> metadata;
  for (const std::pair<std::string, std::string>& entry : channel.metadata) {
    putString(metadata, entry.first);
    putString(metadata, entry.second);
  }
  putU32(body, static_cast<std::uint32_t>(metadata.size()));
  body.insert(body.end(), metadata.begin(), metadata.end());
}

std::uint16_t McapWriter::addSchema(const std::string& name, const std::string& encoding,
                                    const std::string& data) {
  if (file_ == nullptr) {
    last_error_ = "the file is not open";
    return 0;
  }
  // The same definition is shared by several topics (three odometry streams,
  // four state strings), so an identical schema is only written once.
  for (const Schema& existing : schemas_) {
    if (existing.name == name && existing.encoding == encoding && existing.data == data) {
      return existing.id;
    }
  }
  if (schemas_.size() >= std::numeric_limits<std::uint16_t>::max() - 1) {
    last_error_ = "too many schemas";
    return 0;
  }

  Schema schema;
  schema.id = static_cast<std::uint16_t>(schemas_.size() + 1);
  schema.name = name;
  schema.encoding = encoding;
  schema.data = data;

  std::vector<std::uint8_t> body;
  appendSchemaRecord(schema, body);
  if (!writeRecord(kOpSchema, body)) {
    return 0;
  }
  schemas_.push_back(schema);
  return schema.id;
}

std::uint16_t McapWriter::addChannel(
    const std::string& topic, std::uint16_t schema_id, const std::string& message_encoding,
    const std::vector<std::pair<std::string, std::string>>& metadata) {
  if (file_ == nullptr) {
    last_error_ = "the file is not open";
    return 0;
  }
  if (channels_.size() >= std::numeric_limits<std::uint16_t>::max() - 1) {
    last_error_ = "too many channels";
    return 0;
  }

  Channel channel;
  channel.id = static_cast<std::uint16_t>(channels_.size() + 1);
  channel.schema_id = schema_id;
  channel.topic = topic;
  channel.message_encoding = message_encoding;
  channel.metadata = metadata;

  std::vector<std::uint8_t> body;
  appendChannelRecord(channel, body);
  if (!writeRecord(kOpChannel, body)) {
    return 0;
  }
  channels_.push_back(channel);
  return channel.id;
}

bool McapWriter::write(std::uint16_t channel_id, std::uint32_t sequence, std::uint64_t log_time,
                       std::uint64_t publish_time, const std::uint8_t* data, std::size_t size) {
  if (file_ == nullptr) {
    last_error_ = "the file is not open";
    return false;
  }
  if (channel_id == 0 || channel_id > channels_.size()) {
    last_error_ = "unknown channel";
    return false;
  }

  std::vector<std::uint8_t> body;
  body.reserve(22 + size);
  putU16(body, channel_id);
  putU32(body, sequence);
  putU64(body, log_time);
  putU64(body, publish_time);
  if (data != nullptr && size > 0) {
    body.insert(body.end(), data, data + size);
  }

  bool flush = false;
  if (chunked_) {
    // The offset the index will point at is where this record starts inside
    // the chunk, so it has to be taken before the record is appended.
    const std::uint64_t offset_in_chunk = chunk_.size();
    appendRecord(chunk_, kOpMessage, body);

    std::vector<std::uint8_t>* entries = nullptr;
    for (std::pair<std::uint16_t, std::vector<std::uint8_t>>& entry : chunk_index_) {
      if (entry.first == channel_id) {
        entries = &entry.second;
        break;
      }
    }
    if (entries == nullptr) {
      chunk_index_.push_back(
          std::pair<std::uint16_t, std::vector<std::uint8_t>>(channel_id, std::vector<std::uint8_t>()));
      entries = &chunk_index_.back().second;
    }
    putU64(*entries, log_time);
    putU64(*entries, offset_in_chunk);

    if (offset_in_chunk == 0) {
      chunk_start_time_ = log_time;
      chunk_end_time_ = log_time;
    } else {
      if (log_time < chunk_start_time_) {
        chunk_start_time_ = log_time;
      }
      if (log_time > chunk_end_time_) {
        chunk_end_time_ = log_time;
      }
    }
    flush = chunk_.size() >= chunk_size_;
  } else if (!writeRecord(kOpMessage, body)) {
    return false;
  }

  Channel& channel = channels_[channel_id - 1];
  ++channel.message_count;
  if (message_count_ == 0 || log_time < start_time_) {
    start_time_ = log_time;
  }
  if (log_time > end_time_) {
    end_time_ = log_time;
  }
  ++message_count_;
  return flush ? flushChunk() : true;
}

bool McapWriter::flushChunk() {
  if (chunk_.empty()) {
    return true;
  }

  ChunkIndex index;
  index.start_time = chunk_start_time_;
  index.end_time = chunk_end_time_;
  index.records_size = chunk_.size();
  index.chunk_offset = offset_;

  std::vector<std::uint8_t> body;
  body.reserve(chunk_.size() + 64);
  putU64(body, chunk_start_time_);
  putU64(body, chunk_end_time_);
  putU64(body, chunk_.size());     // uncompressed_size
  putU32(body, 0);                 // uncompressed_crc, left at "not computed"
  putString(body, std::string());  // an empty compression name means none
  putU64(body, chunk_.size());     // the length of the records that follow
  body.insert(body.end(), chunk_.begin(), chunk_.end());
  if (!writeRecord(kOpChunk, body)) {
    return false;
  }
  index.chunk_length = offset_ - index.chunk_offset;

  // One MessageIndex per channel present in the chunk, immediately after it.
  // The ChunkIndex records where each of them landed.
  const std::uint64_t index_start = offset_;
  for (const std::pair<std::uint16_t, std::vector<std::uint8_t>>& entry : chunk_index_) {
    index.index_offsets.push_back(
        std::pair<std::uint16_t, std::uint64_t>(entry.first, offset_));
    body.clear();
    putU16(body, entry.first);
    putU32(body, static_cast<std::uint32_t>(entry.second.size()));
    body.insert(body.end(), entry.second.begin(), entry.second.end());
    if (!writeRecord(kOpMessageIndex, body)) {
      return false;
    }
  }
  index.index_length = offset_ - index_start;

  chunk_indexes_.push_back(index);
  chunk_.clear();
  chunk_index_.clear();
  chunk_start_time_ = 0;
  chunk_end_time_ = 0;
  return true;
}

std::uint64_t McapWriter::messageCountFor(std::uint16_t channel_id) const {
  if (channel_id == 0 || channel_id > channels_.size()) {
    return 0;
  }
  return channels_[channel_id - 1].message_count;
}

bool McapWriter::writeSummary() {
  // Whatever is still buffered belongs in the data section, before it ends.
  if (!flushChunk()) {
    return false;
  }

  std::vector<std::uint8_t> body;

  // DataEnd closes the data section. The CRC is left at zero, which the
  // specification defines as "not computed" rather than as a mismatch.
  putU32(body, 0);
  if (!writeRecord(kOpDataEnd, body)) {
    return false;
  }

  const std::uint64_t summary_start = offset_;

  const std::uint64_t schemas_start = offset_;
  for (const Schema& schema : schemas_) {
    body.clear();
    appendSchemaRecord(schema, body);
    if (!writeRecord(kOpSchema, body)) {
      return false;
    }
  }
  const std::uint64_t schemas_length = offset_ - schemas_start;

  const std::uint64_t channels_start = offset_;
  for (const Channel& channel : channels_) {
    body.clear();
    appendChannelRecord(channel, body);
    if (!writeRecord(kOpChannel, body)) {
      return false;
    }
  }
  const std::uint64_t channels_length = offset_ - channels_start;

  // The chunk indexes are the seekable part of the summary: they say which
  // time range lives in which chunk, and where that chunk's per channel
  // message index is.
  const std::uint64_t chunk_indexes_start = offset_;
  for (const ChunkIndex& index : chunk_indexes_) {
    body.clear();
    putU64(body, index.start_time);
    putU64(body, index.end_time);
    putU64(body, index.chunk_offset);
    putU64(body, index.chunk_length);
    std::vector<std::uint8_t> offsets;
    for (const std::pair<std::uint16_t, std::uint64_t>& entry : index.index_offsets) {
      putU16(offsets, entry.first);
      putU64(offsets, entry.second);
    }
    putU32(body, static_cast<std::uint32_t>(offsets.size()));
    body.insert(body.end(), offsets.begin(), offsets.end());
    putU64(body, index.index_length);
    putString(body, std::string());  // uncompressed, as in the Chunk record
    putU64(body, index.records_size);  // compressed_size
    putU64(body, index.records_size);  // uncompressed_size
    if (!writeRecord(kOpChunkIndex, body)) {
      return false;
    }
  }
  const std::uint64_t chunk_indexes_length = offset_ - chunk_indexes_start;

  const std::uint64_t statistics_start = offset_;
  body.clear();
  putU64(body, message_count_);
  putU16(body, static_cast<std::uint16_t>(schemas_.size()));
  putU32(body, static_cast<std::uint32_t>(channels_.size()));
  putU32(body, 0);  // attachment_count
  putU32(body, 0);  // metadata_count
  putU32(body, static_cast<std::uint32_t>(chunk_indexes_.size()));
  putU64(body, startTime());
  putU64(body, end_time_);
  {
    std::vector<std::uint8_t> counts;
    for (const Channel& channel : channels_) {
      putU16(counts, channel.id);
      putU64(counts, channel.message_count);
    }
    putU32(body, static_cast<std::uint32_t>(counts.size()));
    body.insert(body.end(), counts.begin(), counts.end());
  }
  if (!writeRecord(kOpStatistics, body)) {
    return false;
  }
  const std::uint64_t statistics_length = offset_ - statistics_start;

  // The offsets let a reader jump straight to a group instead of scanning.
  const std::uint64_t summary_offset_start = offset_;
  const struct {
    std::uint8_t opcode;
    std::uint64_t start;
    std::uint64_t length;
  } groups[4] = {{kOpSchema, schemas_start, schemas_length},
                 {kOpChannel, channels_start, channels_length},
                 {kOpChunkIndex, chunk_indexes_start, chunk_indexes_length},
                 {kOpStatistics, statistics_start, statistics_length}};
  for (const auto& group : groups) {
    if (group.length == 0) {
      continue;
    }
    body.clear();
    body.push_back(group.opcode);
    putU64(body, group.start);
    putU64(body, group.length);
    if (!writeRecord(kOpSummaryOffset, body)) {
      return false;
    }
  }

  body.clear();
  putU64(body, summary_start);
  putU64(body, summary_offset_start);
  putU32(body, 0);  // summary_crc, not computed
  if (!writeRecord(kOpFooter, body)) {
    return false;
  }

  return writeRaw(kMagic, sizeof(kMagic));
}

bool McapWriter::close() {
  if (file_ == nullptr) {
    return true;
  }
  const bool ok = writeSummary();
  std::fclose(file_);
  file_ = nullptr;
  return ok;
}

}  // namespace rsf
