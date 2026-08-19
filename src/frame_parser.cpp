// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/frame_parser.hpp"

#include <algorithm>

#include "rsf/crc.hpp"

namespace rsf {

FrameParser::FrameParser() : FrameParser(ParserOptions{}) {}

FrameParser::FrameParser(const ParserOptions& options)
    : options_(options), layout_(options.layout), candidates_(candidateLayouts(options.layout)) {
  if (options_.layout_confirmations == 0) {
    options_.layout_confirmations = 1;
  }
  // With detection disabled the configured layout is authoritative from the
  // first byte, which also lets verify_crc be turned off.
  layout_resolved_ = !options_.auto_detect_layout;
}

void FrameParser::append(const std::uint8_t* data, std::size_t size) {
  if (data == nullptr || size == 0) {
    return;
  }

  if (read_pos_ == buffer_.size()) {
    buffer_.clear();
    read_pos_ = 0;
  } else if (read_pos_ >= options_.compact_threshold) {
    compact();
  }

  buffer_.insert(buffer_.end(), data, data + size);
  stats_.bytes_received += size;
}

void FrameParser::reset() {
  buffer_.clear();
  read_pos_ = 0;
  layout_ = options_.layout;
  layout_resolved_ = !options_.auto_detect_layout;
  pending_count_ = 0;
  consecutive_failures_ = 0;
}

void FrameParser::compact() {
  if (read_pos_ == 0) {
    return;
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(read_pos_));
  read_pos_ = 0;
}

bool FrameParser::findSync() {
  const std::size_t end = buffer_.size();
  if (end < read_pos_ + 2) {
    return false;
  }

  const std::uint8_t* base = buffer_.data();
  if (base[read_pos_] == kSyncByte0 && base[read_pos_ + 1] == kSyncByte1) {
    return true;
  }

  for (std::size_t scan = read_pos_ + 1; scan + 1 < end; ++scan) {
    if (base[scan] == kSyncByte0 && base[scan + 1] == kSyncByte1) {
      stats_.bytes_discarded += scan - read_pos_;
      ++stats_.resyncs;
      read_pos_ = scan;
      return true;
    }
  }

  // No sync pair in the buffer. Everything but a trailing 'S', which may be the
  // first half of a pair split across two reads, is unusable.
  const std::size_t keep = (base[end - 1] == kSyncByte0) ? end - 1 : end;
  stats_.bytes_discarded += keep - read_pos_;
  ++stats_.resyncs;
  read_pos_ = keep;
  return false;
}

FrameParser::TryResult FrameParser::tryLayout(const FrameLayout& layout, std::size_t available,
                                              MessageHeader& header, std::size_t& payload_size,
                                              std::size_t& frame_size) const {
  const std::uint8_t* p = buffer_.data() + read_pos_;

  if (!decodeHeader(p, layout, header)) {
    return TryResult::kRejected;
  }
  if (!isKnownMessageType(static_cast<std::uint8_t>(header.message_type))) {
    return TryResult::kRejected;
  }

  const std::size_t overhead = (layout.length_convention == LengthConvention::kExcludesCrc)
                                   ? kHeaderSize
                                   : kHeaderSize + kCrcSize;
  if (header.length < overhead) {
    return TryResult::kRejected;
  }

  payload_size = static_cast<std::size_t>(header.length) - overhead;
  if (payload_size > options_.max_payload_size) {
    return TryResult::kRejected;
  }

  if (header.message_type == MessageType::kData) {
    if (!isKnownDataType(header.sub_type) ||
        !isPlausiblePayloadSize(header.dataType(), payload_size)) {
      return TryResult::kRejected;
    }
  } else if (payload_size > options_.max_non_data_payload_size) {
    return TryResult::kRejected;
  }

  frame_size = kHeaderSize + payload_size + kCrcSize;
  if (available < frame_size) {
    return TryResult::kIncomplete;
  }

  if (options_.verify_crc || !layout_resolved_) {
    const std::uint16_t calculated = crc16Ccitt(p, kHeaderSize + payload_size);
    const std::uint16_t received = readU16(p + kHeaderSize + payload_size, layout.crc_order);
    if (calculated != received) {
      return TryResult::kRejected;
    }
  }

  return TryResult::kAccepted;
}

void FrameParser::onAccepted(const FrameLayout& layout) {
  consecutive_failures_ = 0;
  if (layout_resolved_) {
    return;
  }

  layout_ = layout;
  if (pending_count_ == 0 || pending_layout_ != layout) {
    pending_layout_ = layout;
    pending_count_ = 1;
  } else {
    ++pending_count_;
  }

  if (pending_count_ >= options_.layout_confirmations) {
    layout_resolved_ = true;
  }
}

void FrameParser::onRejected() {
  ++stats_.crc_errors;
  if (!options_.auto_detect_layout || !layout_resolved_) {
    return;
  }
  // The latched layout is no longer explaining the stream; fall back to
  // detection rather than discarding every frame from here on.
  if (++consecutive_failures_ >= kMaxConsecutiveFailures) {
    layout_resolved_ = false;
    pending_count_ = 0;
    consecutive_failures_ = 0;
  }
}

bool FrameParser::next(FrameView& out) {
  for (;;) {
    if (bufferedBytes() < kMinFrameSize) {
      return false;
    }
    if (!findSync()) {
      return false;
    }

    const std::size_t available = bufferedBytes();
    if (available < kMinFrameSize) {
      return false;
    }

    MessageHeader header;
    std::size_t payload_size = 0;
    std::size_t frame_size = 0;
    bool accepted = false;
    bool incomplete = false;
    FrameLayout accepted_layout = layout_;

    if (layout_resolved_) {
      const TryResult result = tryLayout(layout_, available, header, payload_size, frame_size);
      accepted = result == TryResult::kAccepted;
      incomplete = result == TryResult::kIncomplete;
    } else {
      for (const FrameLayout& candidate : candidates_) {
        MessageHeader candidate_header;
        std::size_t candidate_payload = 0;
        std::size_t candidate_frame = 0;
        const TryResult result =
            tryLayout(candidate, available, candidate_header, candidate_payload, candidate_frame);
        if (result == TryResult::kAccepted) {
          header = candidate_header;
          payload_size = candidate_payload;
          frame_size = candidate_frame;
          accepted_layout = candidate;
          accepted = true;
          break;
        }
        // Remember that at least one reading is plausible but truncated, so the
        // caller waits for more data instead of resynchronising over a frame
        // that has simply not arrived in full yet.
        incomplete = incomplete || result == TryResult::kIncomplete;
      }
    }

    if (accepted) {
      out.header = header;
      out.payload = payload_size > 0 ? buffer_.data() + read_pos_ + kHeaderSize : nullptr;
      out.payload_size = payload_size;
      read_pos_ += frame_size;
      ++stats_.frames_accepted;
      onAccepted(accepted_layout);
      return true;
    }

    if (incomplete) {
      return false;
    }

    // The bytes at the sync position cannot form a frame under any accepted
    // layout. Step over them and hunt for the next candidate.
    onRejected();
    ++read_pos_;
    ++stats_.bytes_discarded;
  }
}

}  // namespace rsf
