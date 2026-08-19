// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), sections 3.1 and 3.7.
//
// SPDX-License-Identifier: Apache-2.0
//
// Transport independent framing.
//
// FrameParser turns an arbitrarily chunked byte stream into whole frames. It is
// deliberately decoupled from the socket so that the same code can be driven by
// a TCP client, a recorded capture, or a WebSocket relay in a viewer backend.

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "rsf/protocol.hpp"

namespace rsf {

// A frame located inside the parser's internal buffer.
//
// `payload` points into that buffer and stays valid only until the next call to
// append() or next() on the same parser. Decode or copy it before continuing.
struct FrameView {
  MessageHeader header;
  const std::uint8_t* payload = nullptr;
  std::size_t payload_size = 0;

  bool isData() const { return header.message_type == MessageType::kData; }
  DataType dataType() const { return header.dataType(); }
};

struct ParserOptions {
  // Starting point for layout resolution, and the layout used verbatim when
  // `auto_detect_layout` is false.
  FrameLayout layout{};

  // Try every layout combination until one produces a valid CRC, then latch it.
  // Turn this off once the dialect of a firmware build is known, to make a
  // corrupt stream fail loudly instead of being reinterpreted.
  bool auto_detect_layout = true;

  // Number of consecutive frames that must agree before a detected layout is
  // latched and the fast path takes over.
  unsigned layout_confirmations = 3;

  // Frames claiming a larger payload are rejected, which bounds the memory a
  // corrupt length field can cost. A 20 Hz cloud of 100k points needs ~2.4 MB.
  std::size_t max_payload_size = 16 * 1024 * 1024;

  // The same bound for ACK, WARN and CMD, which carry at most a short text.
  // Without it, a false 'SP' pair inside a point cloud payload can decode as an
  // ACK claiming megabytes: the frame then reads as merely incomplete, so the
  // parser emits nothing at all until that many bytes have arrived. Data frames
  // are already constrained by isPlausiblePayloadSize().
  std::size_t max_non_data_payload_size = 64 * 1024;

  // Verify the CRC trailer of every frame. Ignored (forced on) while the layout
  // is still being detected, because the CRC is what disambiguates it.
  bool verify_crc = true;

  // Consumed bytes are dropped from the front of the buffer once at least this
  // many have accumulated.
  std::size_t compact_threshold = 256 * 1024;
};

struct ParserStats {
  std::uint64_t bytes_received = 0;
  std::uint64_t frames_accepted = 0;
  // Frames rejected at a sync position, whether because the CRC did not match
  // or because the header could not describe a valid frame. A false 'SP' pair
  // inside discarded data counts here too.
  std::uint64_t crc_errors = 0;
  std::uint64_t resyncs = 0;          // times the reader had to hunt for 'SP'
  std::uint64_t bytes_discarded = 0;  // bytes skipped while resynchronising
};

class FrameParser {
 public:
  FrameParser();
  explicit FrameParser(const ParserOptions& options);

  // Adds received bytes to the buffer. Invalidates any FrameView previously
  // returned by next().
  void append(const std::uint8_t* data, std::size_t size);

  // Extracts the next complete frame. Returns false when more data is needed;
  // damaged frames are skipped internally and never surface to the caller.
  bool next(FrameView& out);

  // Drops all buffered data and forgets a latched layout. Call after a
  // reconnect, since the peer may be a different firmware build.
  void reset();

  bool layoutResolved() const { return layout_resolved_; }
  const FrameLayout& layout() const { return layout_; }

  const ParserStats& stats() const { return stats_; }
  const ParserOptions& options() const { return options_; }

  std::size_t bufferedBytes() const { return buffer_.size() - read_pos_; }

 private:
  enum class TryResult {
    kAccepted,     // header, length and CRC all check out
    kIncomplete,   // plausible, but the frame is not fully buffered yet
    kRejected,     // this layout cannot explain the bytes
  };

  TryResult tryLayout(const FrameLayout& layout, std::size_t available, MessageHeader& header,
                      std::size_t& payload_size, std::size_t& frame_size) const;

  bool findSync();
  void compact();
  void onAccepted(const FrameLayout& layout);
  void onRejected();

  // A latched layout that starts failing is abandoned after this many
  // consecutive bad frames, so a wrong guess cannot wedge the stream forever.
  static constexpr unsigned kMaxConsecutiveFailures = 32;

  ParserOptions options_;
  std::vector<std::uint8_t> buffer_;
  std::size_t read_pos_ = 0;

  FrameLayout layout_;
  bool layout_resolved_ = false;
  FrameLayout pending_layout_;
  unsigned pending_count_ = 0;
  unsigned consecutive_failures_ = 0;
  std::vector<FrameLayout> candidates_;

  ParserStats stats_;
};

}  // namespace rsf
