/// @file
/// Finds frames in a stream of bytes that arrives in chunks of any size.
///
/// No I/O happens here: the caller reads bytes from wherever they come and feeds them in.
///
///     constexpr mav::Table table{mavlink::common::entries()};
///     mav::Parser parser{table};
///
///     // for every read():
///     parser.feed(bytes_read, [&](const mav::Received& received) {
///       HEARTBEAT beat;
///       if (mav::decode(received.frame, beat)) { ... }
///     });
///
/// mav::Receiver is the same with the signature check added.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "address.hpp"
#include "crc.hpp"
#include "entry.hpp"
#include "frame.hpp"
#include "signing.hpp"

namespace mav {

/// What the checksum of a received frame turned out to be.
enum class CrcStatus : std::uint8_t {
  good,
  bad,          ///< Known message, wrong CRC.
  not_checked,  ///< Unknown message: there is no CRC_EXTRA to check with.
};

/// A frame the parser found. `frame` points into the caller's chunk or into the parser and is
/// valid only during the callback.
struct Received {
  FrameView frame;     ///< The frame's bytes; see the lifetime note above.
  const Entry* entry;  ///< Null if the message ID is not in the table.
  CrcStatus crc;       ///< Whether the checksum was right, wrong, or could not be checked.

  /// The parser does not check signatures and leaves this at not_checked; mav::Receiver does.
  SignatureStatus signature = SignatureStatus::not_checked;

  /// Who sent the frame.
  constexpr Address source() const { return source_of(frame); }

  /// Who the frame is for; zero means "all". Of an unknown message only a wide target
  /// system can be seen.
  constexpr Address target() const { return target_of(frame, entry); }
};

/// What a Parser delivers besides good frames. By default nothing: a frame that is unknown
/// or has a wrong CRC is treated as noise and searched for a real frame inside. A router
/// that forwards messages it does not know sets deliver_unknown.
struct ParserOptions {
  /// Deliver frames with an unknown message ID. Their CRC cannot be checked, so garbage that
  /// looks like a frame is delivered too.
  bool deliver_unknown = false;
  /// Deliver frames of a known message with a wrong CRC and continue after them. If the
  /// candidate was garbage, a real frame that starts inside it is lost.
  bool deliver_bad_crc = false;
};

/// Counters of a Parser since it was made.
struct ParserStats {
  std::uint32_t frames = 0;         ///< Frames delivered.
  std::uint32_t skipped_bytes = 0;  ///< Bytes that were not part of any delivered frame.
  /// Complete frames of a known message with a wrong CRC, delivered or not. On a clean link
  /// these are damaged frames; in noise, bytes that happened to look like a frame.
  std::uint32_t crc_errors = 0;
};

/// Finds frames in a byte stream. One per link, about 330 bytes: the size of one frame, to
/// hold a frame that is cut by the end of a chunk.
///
/// After noise, or a frame that fails its check, the search goes on from the very next byte,
/// so a real frame that starts inside a false one is still found.
class Parser {
 public:
  /// `table` holds the messages whose CRC can be checked; all others are unknown.
  constexpr explicit Parser(Table table, ParserOptions options = {}) : table_(table), options_(options) {}

  /// Consumes all of `chunk` and calls on_frame(const Received&) for each frame found.
  /// A frame that lies wholly inside `chunk` is not copied. A frame cut by the end of the
  /// chunk is kept in the parser until the rest arrives. A ring buffer that wraps is fed as
  /// two calls.
  template <class OnFrame>
  constexpr void feed(std::span<const std::byte> chunk, OnFrame&& on_frame) {
    // First finish what an earlier chunk left behind.
    while (kept_ != 0) {
      const std::span<const std::byte> kept(kept_bytes_.data(), kept_);
      if (kept[0] != std::byte{magic_v2}) {
        // Left over after a frame or a false start: move on to the next start byte.
        const auto next = std::find(kept.begin(), kept.end(), std::byte{magic_v2});
        const std::size_t skip = static_cast<std::size_t>(next - kept.begin());
        stats_.skipped_bytes += skip;
        drop_kept(skip);
        continue;
      }
      const Candidate c = examine(kept);
      if (c.verdict == Verdict::incomplete) {
        const std::size_t take = std::min(c.size - kept_, chunk.size());
        if (take == 0) {
          return;  // chunk used up, still waiting
        }
        std::copy_n(chunk.begin(), take, kept_bytes_.begin() + kept_);
        kept_ += take;
        chunk = chunk.subspan(take);
      } else if (c.verdict == Verdict::frame) {
        deliver(kept.first(c.size), c, on_frame);
        drop_kept(c.size);
      } else {
        // Not a frame: give up its first byte only, a real frame may start right after it.
        stats_.skipped_bytes += 1;
        drop_kept(1);
      }
    }

    // Then work in the caller's memory.
    while (!chunk.empty()) {
      const auto start = std::find(chunk.begin(), chunk.end(), std::byte{magic_v2});
      stats_.skipped_bytes += static_cast<std::size_t>(start - chunk.begin());
      chunk = chunk.subspan(static_cast<std::size_t>(start - chunk.begin()));
      if (chunk.empty()) {
        return;
      }
      const Candidate c = examine(chunk);
      if (c.verdict == Verdict::incomplete) {
        // The whole rest is one unfinished candidate; it is shorter than a frame.
        std::copy(chunk.begin(), chunk.end(), kept_bytes_.begin());
        kept_ = chunk.size();
        return;
      }
      if (c.verdict == Verdict::frame) {
        deliver(chunk.first(c.size), c, on_frame);
        chunk = chunk.subspan(c.size);
      } else {
        stats_.skipped_bytes += 1;
        chunk = chunk.subspan(1);
      }
    }
  }

  /// Tells the parser that the unfinished frame it is waiting for will not be completed: the
  /// datagram ended, or the line went quiet for too long. Frames that arrived whole behind a
  /// false start are delivered now; without this they wait until enough further bytes come.
  template <class OnFrame>
  constexpr void flush(OnFrame&& on_frame) {
    while (kept_ != 0) {
      const std::span<const std::byte> kept(kept_bytes_.data(), kept_);
      const Candidate c =
          kept[0] == std::byte{magic_v2} ? examine(kept) : Candidate{Verdict::not_a_frame, 0, nullptr, {}};
      if (c.verdict == Verdict::frame) {
        deliver(kept.first(c.size), c, on_frame);
        drop_kept(c.size);
      } else {
        stats_.skipped_bytes += 1;
        drop_kept(1);
      }
    }
  }

  /// Forgets an unfinished frame, for example after the link was reopened.
  constexpr void reset() { kept_ = 0; }

  /// Frames delivered and bytes skipped so far.
  constexpr const ParserStats& stats() const { return stats_; }

 private:
  enum class Verdict : std::uint8_t { frame, not_a_frame, incomplete };

  struct Candidate {
    Verdict verdict;
    std::size_t size;    // frame: its size; incomplete: how many bytes are needed to go on
    const Entry* entry;  // frame only
    CrcStatus crc;       // frame only
  };

  // Judges the bytes at the start of `data`, which begins with the start byte.
  constexpr Candidate examine(std::span<const std::byte> data) {
    constexpr std::size_t flags_end = 3;  // magic, length, incompat flags
    if (data.size() < flags_end) {
      return {Verdict::incomplete, flags_end, nullptr, {}};
    }
    const std::uint8_t payload_size = static_cast<std::uint8_t>(data[1]);
    const std::uint8_t incompat = static_cast<std::uint8_t>(data[2]);
    if ((incompat & ~iflag_known) != 0) {
      return {Verdict::not_a_frame, 0, nullptr, {}};
    }
    const std::size_t size =
        header_layout(incompat).payload + payload_size + crc_size + ((incompat & iflag_signed) ? signature_size : 0);
    if (data.size() < size) {
      return {Verdict::incomplete, size, nullptr, {}};
    }

    const FrameView frame = *FrameView::from(data.first(size));
    const Entry* const entry = table_.find(frame.message_id());
    if (entry == nullptr) {
      return {options_.deliver_unknown ? Verdict::frame : Verdict::not_a_frame, size, nullptr, CrcStatus::not_checked};
    }
    Crc crc;
    crc.add(frame.crc_input());
    crc.add(entry->crc_extra);
    if (crc.value() == frame.crc()) {
      return {Verdict::frame, size, entry, CrcStatus::good};
    }
    ++stats_.crc_errors;
    return {options_.deliver_bad_crc ? Verdict::frame : Verdict::not_a_frame, size, entry, CrcStatus::bad};
  }

  template <class OnFrame>
  constexpr void deliver(std::span<const std::byte> bytes, const Candidate& c, OnFrame& on_frame) {
    ++stats_.frames;
    on_frame(Received{*FrameView::from(bytes), c.entry, c.crc, SignatureStatus::not_checked});
  }

  constexpr void drop_kept(std::size_t count) {
    std::copy(kept_bytes_.begin() + count, kept_bytes_.begin() + kept_, kept_bytes_.begin());
    kept_ -= count;
  }

  Table table_;
  ParserOptions options_;
  ParserStats stats_;
  std::size_t kept_ = 0;
  std::array<std::byte, max_frame_size> kept_bytes_{};  // the start of an unfinished frame
};

/// The receiving side of one link: a Parser and, if the link has a key, the signature check.
/// The counterpart of mav::Sender; both share the link's SigningLink, as its timestamp is one.
///
/// With a key, every frame whose CRC is not bad gets its signature checked, also a frame of
/// an unknown message (the signature does not depend on knowing the message). Nothing is
/// dropped for its signature: `signature` in what is delivered says what was found, and the
/// caller decides, for example to let some messages through unsigned.
///
/// N is the number of signing senders remembered (see SigningStreams).
template <std::size_t N = 16>
class Receiver {
 public:
  /// Without `signing` nothing is checked and `signature` stays at not_checked.
  constexpr explicit Receiver(Table table, SigningLink* signing = nullptr, ParserOptions options = {})
      : parser_(table, options), signing_(signing) {}

  /// As Parser::feed().
  template <class OnFrame>
  constexpr void feed(std::span<const std::byte> chunk, OnFrame&& on_frame) {
    parser_.feed(chunk, [&](const Received& found) { deliver(found, on_frame); });
  }

  /// As Parser::flush().
  template <class OnFrame>
  constexpr void flush(OnFrame&& on_frame) {
    parser_.flush([&](const Received& found) { deliver(found, on_frame); });
  }

  /// Forgets an unfinished frame. The signing senders are kept: forgetting them would let old
  /// frames be replayed.
  constexpr void reset() { parser_.reset(); }

  /// As Parser::stats().
  constexpr const ParserStats& stats() const { return parser_.stats(); }

 private:
  template <class OnFrame>
  constexpr void deliver(const Received& found, OnFrame& on_frame) {
    Received checked = found;
    if (signing_ != nullptr && found.crc != CrcStatus::bad) {
      checked.signature = streams_.verify(found.frame, *signing_);
    }
    on_frame(checked);
  }

  Parser parser_;
  SigningLink* signing_;
  SigningStreams<N> streams_;
};

}  // namespace mav
