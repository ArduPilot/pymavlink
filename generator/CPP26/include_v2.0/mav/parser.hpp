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
///
/// Frames of MAVLink 1 and MAVLink 2 are found alike, also mixed in one stream;
/// `received.frame.version()` tells which one it is.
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

/// What a Parser delivers besides good frames. By default nothing: a frame with a wrong CRC
/// or of an unknown message is passed over, or taken for noise and searched for a real frame
/// inside (see Parser). A router that forwards messages it does not know sets
/// deliver_unknown.
struct ParserOptions {
  /// Deliver frames with an unknown message ID. Their CRC cannot be checked, so garbage that
  /// looks like a frame is delivered too.
  bool deliver_unknown = false;
  /// Deliver frames of a known message with a wrong CRC and continue after them. If the
  /// candidate was garbage, a real frame that starts inside it is lost.
  bool deliver_bad_crc = false;
  /// Find MAVLink 1 frames as well. They cannot be signed and name systems with one byte.
  /// Switch it off where only MAVLink 2 is spoken: their start byte in noise then starts no
  /// search.
  bool mavlink1 = true;
};

/// Counters of a Parser since it was made.
struct ParserStats {
  std::uint32_t frames = 0;         ///< Frames delivered.
  std::uint32_t v1_frames = 0;      ///< Those of them that were MAVLink 1.
  std::uint32_t skipped_bytes = 0;  ///< Bytes that were not part of any delivered frame.
  /// Complete frames of a known message with a wrong CRC, delivered or not. On a clean link
  /// these are damaged frames; in noise, bytes that happened to look like a frame.
  std::uint32_t crc_errors = 0;
  /// Frames of messages that are not in the table, delivered or skipped whole. If this grows
  /// and `frames` does not, the other side speaks a dialect the table does not have.
  std::uint32_t unknown_frames = 0;
};

/// Finds frames in a byte stream. One per link, about 330 bytes: the size of one frame, to
/// hold a frame that is cut by the end of a chunk.
///
/// After noise the search goes on from the very next byte, so a real frame that starts
/// inside a false one is still found.
///
/// A payload may hold anything, also bytes that somebody else chose: a file, corrections for
/// a GPS, a tunnelled serial stream. If those bytes were searched, a frame written into them
/// would be delivered as if its sender had sent it. Two kinds of frame are not delivered and
/// would be searched: one of a message that is not in the table, which has no check to
/// fail, and one that fails its check, which a single wrong bit is enough for. So what
/// follows decides. Such a frame followed by the start of the next frame, or by the end of
/// the data when flush() is called, is taken for a real one and passed over whole. Followed
/// by anything else it is taken for noise and searched. A frame that fails its check is
/// judged so only right after another frame; after noise, what looks like a frame and fails
/// its check is most likely more noise, and is searched.
///
/// Searching has a price: what looks like a frame is checked with a CRC over all of it, and
/// in bytes of which every one starts such a frame that is a whole frame's work for each
/// byte, a hundred times that of clean frames. So the work is counted. Every byte checked in
/// a frame that failed and was then searched adds one to the count, every byte of a frame
/// delivered takes `noise_per_frame_byte` from it, and while the count stands at
/// `noise_limit`, a frame that fails its check is passed over whole, whatever follows it.
/// That is how the C parser treats every such frame. It can pass over a real frame, and it
/// bounds the work: no stream costs more than a few times what clean frames cost.
///
/// That holds while the parser is in step with the sender. After real noise, or when it
/// starts to listen in the middle of a frame, it may find a frame inside a payload, as any
/// MAVLink parser may; only signing protects against that.
///
/// How it works. A start byte and the one or two bytes after it say how long a frame that
/// starts there would be. Those bytes are a candidate, and examine() gives its verdict:
///
///  - a frame: its CRC fits, or the caller asked for the others too. Delivered; the search
///    goes on behind it.
///  - passed over: a frame that cannot be delivered, taken for a real one all the same (see
///    above). The search goes on behind it, not inside it.
///  - noise: the start byte was no start. The search goes on at the very next byte, which is
///    inside the candidate: its other bytes are looked at again.
///  - unfinished: bytes are missing, the rest of it or the one byte that follows it. Nothing
///    is decided until they come.
///
/// Every byte is read where the caller has it. Only an unfinished candidate at the end of a
/// chunk is copied into the parser, and it alone: feed() never looks at the bytes of an
/// earlier call, and the caller may reuse its buffer at once. The next call first deals with
/// what was kept, taking no more bytes from the new chunk than the kept candidate needs, and
/// then goes on in the new chunk.
///
/// What is found does not depend on how the stream is cut into chunks: each verdict is given
/// only when all the bytes it depends on are there, and the state that goes into it
/// (in step or not, the count of wasted work) changes with the verdicts alone. The tests
/// feed every stream cut at every place and in random pieces and want the same frames.
class Parser {
 public:
  /// How many bytes may be checked in vain before frames that fail their check are no longer
  /// searched, and how many of them each byte of a delivered frame makes up for (see above).
  /// In the test with heavy noise twice as many bytes are checked in vain as are delivered.
  static constexpr std::size_t noise_limit = 8 * max_frame_size;
  static constexpr std::size_t noise_per_frame_byte = 4;

  /// `table` holds the messages whose CRC can be checked; all others are unknown.
  constexpr explicit Parser(Table table, ParserOptions options = {}) : table_(table), options_(options) {}

  /// Consumes all of `chunk` and calls on_frame(const Received&) for each frame found.
  /// A frame that lies wholly inside `chunk` is not copied. A frame cut by the end of the
  /// chunk is kept in the parser until the rest arrives. A ring buffer that wraps is fed as
  /// two calls.
  template <class OnFrame>
  constexpr void feed(std::span<const std::byte> chunk, OnFrame&& on_frame) {
    // First finish what an earlier chunk left behind: an unfinished candidate, with its start
    // byte in front. Once it turns out to be noise, the kept bytes behind its start byte are
    // searched like any others, here, and they can hold further candidates: a real frame
    // that began inside the false one, finished or not. So this is a loop, and it ends when
    // nothing is kept any more or the chunk has no more of the bytes that are needed.
    while (kept_ != 0) {
      const std::span<const std::byte> kept(kept_bytes_.data(), kept_);
      if (!is_start(kept[0])) {
        // The start byte of a false candidate was given up below, and what is in front now
        // starts no frame: move on to the next start byte among the kept bytes.
        const std::size_t skip = to_start(kept);
        stats_.skipped_bytes += static_cast<std::uint32_t>(skip);
        drop_kept(skip);
        in_step_ = false;
        continue;
      }
      const Candidate c = examine(kept);
      if (c.verdict == Verdict::incomplete) {
        // Take what it needs, and no more: the bytes behind it stay in the chunk, where a
        // frame is delivered without a copy. What it needs can grow: two or three bytes tell
        // the size, then the whole candidate is needed, then perhaps the byte that follows.
        // Each time the loop comes back here with more. It never needs more than a frame and
        // one byte, which is what kept_bytes_ holds.
        const std::size_t take = std::min(c.size - kept_, chunk.size());
        if (take == 0) {
          return;  // chunk used up, still waiting
        }
        std::copy_n(chunk.begin(), take, kept_bytes_.begin() + kept_);
        kept_ = static_cast<std::uint16_t>(kept_ + take);
        chunk = chunk.subspan(take);
        if (kept_ < c.size) {
          // Still not enough, so the chunk is used up. Returning here, and not through the
          // loop, saves a second look at the candidate for every call that brings a byte.
          return;
        }
      } else if (c.verdict == Verdict::frame) {
        deliver(kept.first(c.size), c, on_frame);
        drop_kept(c.size);
      } else if (c.verdict == Verdict::skip) {
        skip(c);
        drop_kept(c.size);
      } else {
        // Not a frame: give up its first byte only, a real frame may start right after it.
        stats_.skipped_bytes += 1;
        drop_kept(1);
        in_step_ = false;
      }
    }

    // Then work in the caller's memory. Nothing is kept now, and `chunk` is what is left of
    // the caller's bytes.
    while (!chunk.empty()) {
      // Bytes between frames that start none are noise, and after noise the parser is out of
      // step: a failed candidate that follows is searched (see Parser).
      const std::size_t noise = to_start(chunk);
      stats_.skipped_bytes += static_cast<std::uint32_t>(noise);
      chunk = chunk.subspan(noise);
      in_step_ = in_step_ && noise == 0;
      if (chunk.empty()) {
        return;
      }
      const Candidate c = examine(chunk);
      if (c.verdict == Verdict::incomplete) {
        // The whole rest is one unfinished candidate: keep it. It fits, as it is shorter
        // than what the candidate needs, a frame and one byte at most. If it later turns
        // out to be noise, the frames inside it are found among the kept bytes, above.
        std::copy(chunk.begin(), chunk.end(), kept_bytes_.begin());
        kept_ = static_cast<std::uint16_t>(chunk.size());
        return;
      }
      if (c.verdict == Verdict::frame) {
        deliver(chunk.first(c.size), c, on_frame);
        chunk = chunk.subspan(c.size);
      } else if (c.verdict == Verdict::skip) {
        skip(c);
        chunk = chunk.subspan(c.size);
      } else {
        // Not a frame: as above, only its first byte is given up.
        stats_.skipped_bytes += 1;
        chunk = chunk.subspan(1);
        in_step_ = false;
      }
    }
  }

  /// Tells the parser that the data ended here and the unfinished frame it is waiting for
  /// will not be completed: call it at the end of every datagram. Frames that arrived whole
  /// behind a false start are delivered now; without this they wait until enough further
  /// bytes come.
  ///
  /// On a serial line there is no such end, only silence. A sender that pauses in the middle
  /// of a frame is not noise: flush() after a time of silence would search the part of the
  /// payload that has arrived. If who fills the payloads is not trusted, call reset() after a
  /// long silence instead, which drops the unfinished frame.
  template <class OnFrame>
  constexpr void flush(OnFrame&& on_frame) {
    // What is kept is a candidate that waits for bytes, which now will not come. If all it
    // waited for was the byte that follows it, the end of the data stands for the start of a
    // frame, and it is passed over. If it is not whole, it is no frame: its start byte is
    // given up and the rest is searched, as in feed(), but with nothing to wait for. So a
    // candidate that is still unfinished falls to the last branch here.
    while (kept_ != 0) {
      const std::span<const std::byte> kept(kept_bytes_.data(), kept_);
      const Candidate c = is_start(kept[0]) ? examine(kept, true) : Candidate{Verdict::not_a_frame, 0, nullptr, {}};
      if (c.verdict == Verdict::frame) {
        deliver(kept.first(c.size), c, on_frame);
        drop_kept(c.size);
      } else if (c.verdict == Verdict::skip) {
        skip(c);
        drop_kept(c.size);
      } else {
        stats_.skipped_bytes += 1;
        drop_kept(1);
        in_step_ = false;
      }
    }
    // What comes next is the start of new data, a datagram for one, and that starts with a
    // frame: back in step, whatever this one ended with.
    in_step_ = true;
  }

  /// Forgets an unfinished frame, for example after the link was reopened. The parser is then
  /// as new, but for its counters: what comes next is taken for the start of a frame.
  constexpr void reset() {
    kept_ = 0;
    in_step_ = true;
    wasted_ = 0;
  }

  /// Frames delivered and bytes skipped so far.
  constexpr const ParserStats& stats() const { return stats_; }

 private:
  enum class Verdict : std::uint8_t {
    frame,        // deliver it
    skip,         // a frame that cannot be delivered: pass over it, do not search it
    not_a_frame,  // noise: go on from the next byte
    incomplete,   // more bytes are needed to tell
  };

  struct Candidate {
    Verdict verdict;
    std::size_t size;    // frame, skip: its size; incomplete: how many bytes are needed to go on
    const Entry* entry;  // the message's entry, null if it is unknown
    CrcStatus crc;       // frame only
  };

  // Judges the bytes at the start of `data`, which begins with the start byte. `at_end` says
  // that no bytes follow `data`. It may be called several times for one candidate, each time
  // with more bytes, until its verdict is another than "incomplete"; it changes the parser's
  // state only with such a verdict, so that the calls before it leave no trace.
  constexpr Candidate examine(std::span<const std::byte> data, bool at_end = false) {
    // What tells the size: magic and length, and in MAVLink 2 the incompat flags, which say
    // whether the header has wide IDs and whether a signature follows the CRC.
    const bool v1 = data[0] == std::byte{magic_v1};
    const std::size_t size_known = v1 ? 2 : 3;
    if (data.size() < size_known) {
      return {Verdict::incomplete, size_known, nullptr, {}};
    }
    // Every length is a valid one, zero too, so a start byte in noise is always a
    // candidate, of 8 to 287 bytes, and only its CRC can tell. The one thing that gives a
    // false MAVLink 2 start away early is a flag nobody knows: with it the size cannot be
    // told, and a real sender that sets it speaks something this library cannot read.
    const std::uint8_t payload_size = static_cast<std::uint8_t>(data[1]);
    std::size_t size = header_size_v1 + payload_size + crc_size;
    if (!v1) {
      const std::uint8_t incompat = static_cast<std::uint8_t>(data[2]);
      if ((incompat & ~iflag_known) != 0) {
        return {Verdict::not_a_frame, 0, nullptr, {}};
      }
      size =
          header_layout(incompat).payload + payload_size + crc_size + ((incompat & iflag_signed) ? signature_size : 0);
    }
    if (data.size() < size) {
      // On a serial line this is also where a frame waits whose sender has paused, and a
      // false start with a large length byte: up to 287 bytes go by before it can be told
      // from a frame. Real frames among them wait until it has failed its check, or until
      // flush() says that it will not be completed.
      return {Verdict::incomplete, size, nullptr, {}};
    }

    // Start byte, flags and size were checked above, which is all from() looks at.
    const FrameView frame = *FrameView::from(data.first(size));
    const Entry* const entry = table_.find(frame.message_id());
    if (entry == nullptr) {
      if (options_.deliver_unknown) {
        return {Verdict::frame, size, nullptr, CrcStatus::not_checked};
      }
      // Nothing to check it with: what follows tells a frame from noise (see Parser).
      return by_what_follows(data, size, at_end, nullptr);
    }
    Crc crc;
    crc.add(frame.crc_input());
    crc.add(entry->crc_extra);
    if (crc.value() == frame.crc()) {
      return {Verdict::frame, size, entry, CrcStatus::good};
    }
    if (options_.deliver_bad_crc) {
      // The caller wants to see it. It is then passed over like a good frame, and what was
      // inside it is not searched: see ParserOptions.
      ++stats_.crc_errors;
      return {Verdict::frame, size, entry, CrcStatus::bad};
    }
    // A damaged frame or noise (see Parser); which one, the bytes themselves do not say.
    //  - Too much work was wasted on noise already: passed over, without a look at what
    //    follows, so that this candidate costs its one CRC and no more.
    //  - Right after a frame: most likely the next frame, damaged, and what follows tells.
    //    This is the case of one wrong bit on a clean link, where the payload must not be
    //    searched. A frame that lost bytes on the way is here too. It is as long as it
    //    says and so reaches into the frame behind it, whose start byte is then, as a rule,
    //    not what follows: it is searched, and the frame behind it is found.
    //  - After noise: taken for more noise, and searched.
    Candidate c{Verdict::not_a_frame, size, entry, {}};
    if (wasted_ >= noise_limit) {
      c.verdict = Verdict::skip;
    } else if (in_step_) {
      c = by_what_follows(data, size, at_end, entry);
    }
    // Counted with the verdict, not with every look: a candidate that waits for the byte
    // that follows it comes here again when the byte is there, and has its CRC computed a
    // second time, which is the price of keeping no state for it.
    stats_.crc_errors += c.verdict != Verdict::incomplete;
    if (c.verdict == Verdict::not_a_frame) {
      // Its bytes will be looked at again, by the candidates that start inside it. Only
      // this adds to the count: a candidate that is passed over costs its bytes one CRC.
      wasted_ = static_cast<std::uint16_t>(wasted_ + size);
    }
    return c;
  }

  // The verdict on a candidate that cannot be delivered: followed by the start of a frame, or
  // by the end of the data, it was a frame and is passed over whole; followed by anything
  // else it is noise. If the byte that follows has not arrived yet, that byte is needed.
  //
  // A good frame does not come here and never waits: it is delivered with its last byte. On
  // a serial line the last frame before a pause, if it is unknown or damaged, is decided
  // when the next byte comes, and until then only the counters are behind. What can wait
  // with it is a good frame inside noise that looks like such a frame: until the next byte,
  // or flush(). A frame counts as following only if this parser would look for it: with
  // MAVLink 1 switched off, its start byte is not one.
  constexpr Candidate by_what_follows(std::span<const std::byte> data, std::size_t size, bool at_end,
                                      const Entry* entry) const {
    if (data.size() == size) {
      return at_end ? Candidate{Verdict::skip, size, entry, {}} : Candidate{Verdict::incomplete, size + 1, entry, {}};
    }
    return {is_start(data[size]) ? Verdict::skip : Verdict::not_a_frame, size, entry, {}};
  }

  template <class OnFrame>
  constexpr void deliver(std::span<const std::byte> bytes, const Candidate& c, OnFrame& on_frame) {
    // A frame is the proof that the parser is in step, and it makes up for work wasted
    // before it.
    in_step_ = true;
    wasted_ = static_cast<std::uint16_t>(wasted_ - std::min(std::size_t{wasted_}, noise_per_frame_byte * bytes.size()));
    ++stats_.frames;
    stats_.v1_frames += bytes[0] == std::byte{magic_v1};
    stats_.unknown_frames += c.entry == nullptr;
    on_frame(Received{*FrameView::from(bytes), c.entry, c.crc, SignatureStatus::not_checked});
  }

  // True for a byte a frame may start with.
  constexpr bool is_start(std::byte b) const {
    return b == std::byte{magic_v2} || (options_.mavlink1 && b == std::byte{magic_v1});
  }

  // How many bytes of `data` come before the first start byte.
  constexpr std::size_t to_start(std::span<const std::byte> data) const {
    const auto at = options_.mavlink1
                        ? std::find_if(data.begin(), data.end(),
                                       [](std::byte b) { return b == std::byte{magic_v2} || b == std::byte{magic_v1}; })
                        : std::find(data.begin(), data.end(), std::byte{magic_v2});
    return static_cast<std::size_t>(at - data.begin());
  }

  // Notes a frame that is passed over. It was taken for a real one, so the parser is in step
  // behind it, but it earns no credit for wasted work: an unknown frame cost no CRC, and a
  // failed one is no proof of anything. Its bytes count as skipped, as nobody got them.
  constexpr void skip(const Candidate& c) {
    in_step_ = true;
    stats_.unknown_frames += c.entry == nullptr;
    stats_.skipped_bytes += static_cast<std::uint32_t>(c.size);
  }

  // Takes `count` bytes off the front of the kept bytes and moves the rest up, so that a
  // candidate always starts at the front. At most a frame's bytes move.
  constexpr void drop_kept(std::size_t count) {
    std::copy(kept_bytes_.begin() + count, kept_bytes_.begin() + kept_, kept_bytes_.begin());
    kept_ = static_cast<std::uint16_t>(kept_ - count);
  }

  Table table_;
  ParserOptions options_;
  // True at the start and after a frame that was delivered or passed over; false once a
  // byte was given up as noise. Here it lies in the padding after the options.
  bool in_step_ = true;
  ParserStats stats_;
  // How many bytes are kept: at most a frame and one byte. Sixteen bits, so that the count
  // of wasted work has room beside it.
  std::uint16_t kept_ = 0;
  // Bytes checked in frames that failed and were searched, less those made up for by frames
  // delivered; never more than noise_limit and one frame.
  std::uint16_t wasted_ = 0;
  // An unfinished candidate from an earlier chunk, its start byte in front (or, while
  // feed() and flush() work on them, what is left of one that was noise). One byte more than
  // a frame: a whole frame that cannot be delivered waits here for the byte that follows it.
  std::array<std::byte, max_frame_size + 1> kept_bytes_{};
};

/// The receiving side of one link: a Parser and, if the link has a key, the signature check.
/// The counterpart of mav::Sender; both share the link's SigningLink, as its timestamp is one.
///
/// With a key, every frame whose CRC is not bad gets its signature checked, also a frame of
/// an unknown message (the signature does not depend on knowing the message). A MAVLink 1
/// frame cannot be signed and is reported as `unsigned_frame`. Nothing is
/// dropped for its signature: `signature` in what is delivered says what was found, and the
/// caller decides, for example to let some messages through unsigned.
///
/// N is the number of signing senders remembered (see SigningStreams). Links that use one
/// key should remember them together, or a frame accepted on one link is accepted again on
/// the next. Give all their receivers the same SigningStreams then, and make them
/// `Receiver<0>`, which holds no memory of its own:
///
///     mav::SigningStreams<32> streams;
///     mav::Receiver<0> radio{table, &radio_signing, {}, streams};
///     mav::Receiver<0> udp{table, &udp_signing, {}, streams};
template <std::size_t N = 16>
class Receiver {
 public:
  /// Without `signing` nothing is checked and `signature` stays at not_checked. With `shared`
  /// the senders are remembered there and not in this receiver.
  constexpr explicit Receiver(Table table, SigningLink* signing = nullptr, ParserOptions options = {},
                              SigningStreamsRef shared = {})
      : parser_(table, options), signing_(signing), shared_(shared) {}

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
      checked.signature = shared_ ? shared_.verify(found.frame, *signing_) : streams_.verify(found.frame, *signing_);
    }
    on_frame(checked);
  }

  Parser parser_;
  SigningLink* signing_;
  SigningStreamsRef shared_;
  SigningStreams<N> streams_;
};

}  // namespace mav
