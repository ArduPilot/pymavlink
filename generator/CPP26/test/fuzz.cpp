// Fuzzing: arbitrary bytes through the receiving side, the decoders, the text writers, the
// encoders and the router, with checks that must hold whatever the bytes are.
//
// The entry point is LLVMFuzzerTestOneInput(), the form fuzzers call. main() is for the rest:
//
//   fuzz <file>...            run the inputs in these files: to reproduce a finding, and the
//                             way AFL++ runs the program (afl-fuzz ... -- ./fuzz @@)
//   fuzz --random <count> [seed]
//                             run inputs made of random bytes; with the sanitizers on, this
//                             is a useful test where no fuzzer is to hand
//
// Build with -fsanitize=address,undefined so that a wrong read or write stops the program.
// A failed check prints what failed and aborts, which a fuzzer records as a crash.
//
// An input is not fed to the parser as it is: random bytes almost never carry a right CRC, so
// the decoders would not be reached. It is read as a recipe for a stream instead:
//
//   byte 0   what the receiver delivers, whether it checks signatures and whether it reads
//            MAVLink 1
//   byte 1   how the stream is cut into chunks
//   then records until the input ends, each starting with a byte whose lowest bit says what
//   follows: noise (bytes copied as they are) or a frame, and whose next bit makes the frame
//   a MAVLink 1 one. A frame is built with any header the format allows, any payload of any
//   length, and the CRC the message needs, or a wrong one; if signed, with a right signature
//   or with input bytes in its place.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "common.hpp"
#include "mav/address.hpp"
#include "mav/codec.hpp"
#include "mav/crc.hpp"
#include "mav/parser.hpp"
#include "mav/raw.hpp"
#include "mav/router.hpp"
#include "mav/sequence.hpp"
#include "mav/signing.hpp"
#include "mav/text.hpp"
#include "mav/visit.hpp"

namespace {

using Bytes = std::vector<std::byte>;

constexpr mav::Table table{mavlink::common::entries()};
constexpr mav::LinkMask all_links = 0xff;
// In units of 10 microseconds since 2015: some day in 2030. All six bytes of a timestamp are
// in use by then.
constexpr std::uint64_t receiver_time = 48'630'000'000'000;
constexpr std::size_t longest_stream = 4096;

constexpr mav::SigningKey key = [] {
  mav::SigningKey k{};
  for (std::size_t i = 0; i < k.size(); ++i) {
    k[i] = static_cast<std::byte>(i * 7 + 1);
  }
  return k;
}();

// What the inputs so far led to, to show that a run reached the code it is meant to test.
struct Totals {
  unsigned long stream_bytes = 0;
  unsigned long frames = 0;
  unsigned long v1_frames = 0;
  unsigned long messages = 0;
  unsigned long v1_messages = 0;
  unsigned long good_signatures = 0;
} totals;

void check(bool holds, const char* what) {
  if (!holds) {
    std::fprintf(stderr, "fuzz: check failed: %s\n", what);
    std::abort();
  }
}

// The input, read front to back. Past its end every byte reads as zero.
struct Input {
  std::span<const std::uint8_t> rest;

  bool empty() const { return rest.empty(); }

  std::uint8_t byte() {
    if (rest.empty()) {
      return 0;
    }
    const std::uint8_t b = rest[0];
    rest = rest.subspan(1);
    return b;
  }

  std::span<const std::uint8_t> take(std::size_t count) {
    const std::span<const std::uint8_t> taken = rest.first(std::min(count, rest.size()));
    rest = rest.subspan(taken.size());
    return taken;
  }
};

void append(Bytes& to, std::span<const std::uint8_t> bytes) {
  for (const std::uint8_t b : bytes) {
    to.push_back(static_cast<std::byte>(b));
  }
}

void append_le(Bytes& to, std::uint32_t value, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    to.push_back(static_cast<std::byte>(value >> (8 * i)));
  }
}

// One frame, built from input bytes.
void add_frame(Input& in, Bytes& stream, bool v1) {
  const std::uint8_t choice = in.byte();
  const bool any_id = choice & 0x01;
  const bool wrong_crc = choice & 0x02;
  const bool right_signature = choice & 0x04;
  // Mostly flags the library knows; sometimes one it must refuse.
  const std::uint8_t incompat = static_cast<std::uint8_t>((choice >> 4) & ((choice & 0x08) ? 0x0f : 0x07));

  const std::span<const mav::Entry> entries = mavlink::common::entries();
  const std::uint32_t number = in.byte() | (in.byte() << 8) | (in.byte() << 16);
  mav::MessageId id = any_id ? mav::MessageId{number} : entries[number % entries.size()].id;
  if (v1 && std::to_underlying(id) > 255) {
    id = mav::MessageId{number & 0xff};
  }
  const mav::Entry* entry = table.find(id);
  const std::uint8_t crc_extra = entry ? entry->crc_extra : in.byte();

  const std::uint8_t compat = in.byte();
  const std::uint8_t sequence = in.byte();
  const std::uint32_t system = in.byte() | (in.byte() << 8) | (in.byte() << 16) | (std::uint32_t{in.byte()} << 24);
  const std::uint8_t component = in.byte();
  const std::uint32_t target = in.byte() | (in.byte() << 8) | (in.byte() << 16) | (std::uint32_t{in.byte()} << 24);
  const std::int64_t stamp_offset = static_cast<std::int8_t>(in.byte()) * std::int64_t{1'000'000};
  const std::span<const std::uint8_t> payload = in.take(in.byte());

  Bytes frame;
  if (v1) {
    frame.push_back(static_cast<std::byte>(mav::magic_v1));
    frame.push_back(static_cast<std::byte>(payload.size()));
    frame.push_back(static_cast<std::byte>(sequence));
    frame.push_back(static_cast<std::byte>(system));
    frame.push_back(static_cast<std::byte>(component));
    frame.push_back(static_cast<std::byte>(std::to_underlying(id)));
    append(frame, payload);
    mav::Crc crc;
    crc.add(std::span<const std::byte>(frame).subspan(1));
    crc.add(crc_extra);
    append_le(frame, crc.value() ^ (wrong_crc ? 0x0100u : 0u), 2);
    stream.insert(stream.end(), frame.begin(), frame.end());
    return;
  }
  frame.push_back(static_cast<std::byte>(mav::magic_v2));
  frame.push_back(static_cast<std::byte>(payload.size()));
  frame.push_back(static_cast<std::byte>(incompat));
  frame.push_back(static_cast<std::byte>(compat));
  frame.push_back(static_cast<std::byte>(sequence));
  append_le(frame, system, (incompat & mav::iflag_sysid32) ? 4 : 1);
  frame.push_back(static_cast<std::byte>(component));
  append_le(frame, std::to_underlying(id), 3);
  if (incompat & mav::iflag_target32) {
    append_le(frame, target, 4);
  }
  append(frame, payload);

  mav::Crc crc;
  crc.add(std::span<const std::byte>(frame).subspan(1));
  crc.add(crc_extra);
  append_le(frame, crc.value() ^ (wrong_crc ? 0x0100u : 0u), 2);

  if (incompat & mav::iflag_signed) {
    if (right_signature) {
      mav::SigningLink sender{key, in.byte(), receiver_time + static_cast<std::uint64_t>(stamp_offset)};
      const std::size_t size = frame.size();
      frame.resize(size + mav::signature_size);
      mav::detail::append_signature(frame, size, sender);
    } else {
      const std::span<const std::uint8_t> block = in.take(mav::signature_size);
      append(frame, block);
      frame.resize(frame.size() + mav::signature_size - block.size());
    }
  }
  stream.insert(stream.end(), frame.begin(), frame.end());
}

Bytes build_stream(Input& in) {
  Bytes stream;
  while (!in.empty() && stream.size() < longest_stream) {
    const std::uint8_t kind = in.byte();
    if (kind & 1) {
      add_frame(in, stream, (kind & 2) != 0);
    } else {
      append(stream, in.take(kind >> 1));
    }
  }
  return stream;
}

// What the receiver delivered: the frame's bytes are copied, as they are valid only during
// the call.
struct Seen {
  Bytes bytes;
  const mav::Entry* entry;
  mav::CrcStatus crc;
  mav::SignatureStatus signature;

  bool operator==(const Seen&) const = default;
};

struct Result {
  std::vector<Seen> seen;
  mav::ParserStats stats;
};

// Feeds the stream in chunks. `cut` 0 is one chunk; any other value seeds the chunk sizes,
// which then go from one byte to a few hundred.
Result receive(std::span<const std::byte> stream, mav::ParserOptions options, bool signing, std::uint8_t cut) {
  Result result;
  mav::SigningLink link{key, 1, receiver_time};
  mav::Receiver<4> receiver{table, signing ? &link : nullptr, options};
  const auto on_frame = [&](const mav::Received& r) {
    result.seen.push_back({Bytes(r.frame.bytes().begin(), r.frame.bytes().end()), r.entry, r.crc, r.signature});
  };
  std::uint32_t state = cut;
  while (!stream.empty()) {
    std::size_t size = stream.size();
    if (cut != 0) {
      state = state * 1664525 + 1013904223;
      const std::size_t most = (state >> 28) < 12 ? 8 : 300;
      size = std::min<std::size_t>(stream.size(), 1 + (state >> 8) % most);
    }
    receiver.feed(stream.first(size), on_frame);
    stream = stream.subspan(size);
  }
  receiver.flush(on_frame);
  result.stats = receiver.stats();
  return result;
}

// Text for a log must be clean whatever the fields hold: valid UTF-8, no control characters
// (those above 0x7f included), neither of the non-characters U+FFFE and U+FFFF, which a YAML
// reader refuses, and for JSON every string, list and object closed.
bool text_is_clean(std::string_view text, bool json) {
  int depth = 0;
  bool in_string = false;
  for (std::size_t i = 0; i < text.size();) {
    const std::size_t length = mav::detail::utf8_length(text.substr(i));
    const char c = text[i];
    if (length == 0 || (static_cast<unsigned char>(c) < 0x20 && !(c == '\n' && !json && !in_string))) {
      return false;
    }
    const std::string_view character = text.substr(i, length);
    if (c == 0x7f || (length == 2 && character < "\xc2\xa0") || character == "\xef\xbf\xbe" ||
        character == "\xef\xbf\xbf") {
      return false;
    }
    if (in_string) {
      if (c == '\\') {
        ++i;  // the escaped character
      } else if (c == '"') {
        in_string = false;
      }
    } else if (c == '"') {
      in_string = true;
    } else if (c == '{' || c == '[') {
      ++depth;
    } else if (c == '}' || c == ']') {
      --depth;
    }
    i += length;
  }
  return !in_string && depth == 0;
}

// A frame with a good CRC: it must decode, be writable as text, and survive being encoded
// and decoded again.
void check_message(mav::FrameView frame) {
  const bool known = mav::visit<^^mavlink::common>(frame, [&](const auto& msg) {
    using M = std::remove_cvref_t<decltype(msg)>;
    std::string text;
    const auto sink = [&](std::string_view piece) { text += piece; };
    mav::to_json(msg, sink);
    check(text_is_clean(text, true), "JSON is not well formed");
    text.clear();
    mav::to_json(msg, sink, {.enum_names = false});
    check(text_is_clean(text, true), "JSON with numbers is not well formed");
    text.clear();
    mav::to_yaml(msg, sink);
    check(text_is_clean(text, false), "YAML is not well formed");

    // Compared as bytes: a float field that is not a number does not equal itself.
    std::array<std::byte, mav::max_frame_size> first{};
    std::array<std::byte, mav::max_frame_size> second{};
    const mav::Address from = mav::source_of(frame);
    const std::size_t size = mav::encode(msg, from, frame.sequence(), first);
    check(size != 0 && size <= mav::max_encoded_size<M>, "a decoded message does not encode");
    const auto encoded = mav::FrameView::from(std::span<const std::byte>(first).first(size));
    check(encoded.has_value() && mav::crc_ok(*encoded, mav::message_info<M>.crc_extra),
          "the encoder wrote a bad frame");
    M again{};
    check(mav::decode(*encoded, again), "the encoder's frame does not decode");
    check(mav::encode(again, from, frame.sequence(), second) == size && first == second,
          "encode, decode, encode changes the message");

    // As a MAVLink 1 frame: refused exactly when it does not fit, and else the message
    // without its extension fields, which decodes and encodes to the same bytes again.
    mav::SystemId target = 0;
    if constexpr (mav::Targeted<M>) {
      target = mav::target(msg).system;
    }
    const bool fits = mav::message_info<M>.id <= 255 && from.system <= 255 && target <= 255;
    const std::size_t old_size = mav::encode_v1(msg, from, frame.sequence(), first);
    check(old_size == (fits ? mav::header_size_v1 + mav::message_info<M>.min_len + mav::crc_size : 0),
          "MAVLink 1 frame of the wrong size, or one where there can be none");
    if (fits) {
      const auto old_frame = mav::FrameView::from(std::span<const std::byte>(first).first(old_size));
      check(old_frame.has_value() && old_frame->version() == mav::Version::v1 &&
                mav::crc_ok(*old_frame, mav::message_info<M>.crc_extra) && mav::source_of(*old_frame) == from,
            "the encoder wrote a bad MAVLink 1 frame");
      M old{};
      check(mav::decode(*old_frame, old), "the encoder's MAVLink 1 frame does not decode");
      check(mav::encode_v1(old, from, frame.sequence(), second) == old_size &&
                std::equal(first.begin(), first.begin() + old_size, second.begin()),
            "encode, decode, encode changes the MAVLink 1 frame");
      ++totals.v1_messages;
    }
  });
  check(known, "a frame with a good CRC is not a message of the dialect");
  ++totals.messages;
}

void run(std::span<const std::uint8_t> data) {
  Input in{data};
  const std::uint8_t setup = in.byte();
  const std::uint8_t cut = in.byte();
  const mav::ParserOptions options{
      .deliver_unknown = (setup & 1) != 0, .deliver_bad_crc = (setup & 2) != 0, .mavlink1 = (setup & 8) == 0};
  const bool signing = setup & 4;
  const Bytes stream = build_stream(in);
  totals.stream_bytes += stream.size();

  // However the stream is cut, the same frames come out.
  const Result whole = receive(stream, options, signing, 0);
  const Result pieces = receive(stream, options, signing, cut | 1);
  check(whole.seen == pieces.seen, "the frames found depend on how the stream is cut");
  check(whole.stats.frames == pieces.stats.frames && whole.stats.skipped_bytes == pieces.stats.skipped_bytes &&
            whole.stats.crc_errors == pieces.stats.crc_errors &&
            whole.stats.unknown_frames == pieces.stats.unknown_frames &&
            whole.stats.v1_frames == pieces.stats.v1_frames,
        "the counters depend on how the stream is cut");

  mav::Router<64> router{all_links};
  mav::SequenceTracker<4> tracker;
  std::size_t delivered = 0;
  std::size_t bad = 0;
  std::size_t old_frames = 0;
  for (const Seen& seen : whole.seen) {
    const auto frame = mav::FrameView::from(seen.bytes);
    check(frame.has_value(), "a delivered frame is not a frame");
    old_frames += frame->version() == mav::Version::v1;
    check(frame->version() == mav::Version::v2 || !frame->is_signed(), "a signed MAVLink 1 frame");
    delivered += seen.bytes.size();
    ++totals.frames;
    totals.good_signatures += seen.signature == mav::SignatureStatus::good;

    const mav::Entry* entry = table.find(frame->message_id());
    check(seen.entry == entry, "a delivered frame has the wrong entry");
    const mav::CrcStatus crc = !entry                                  ? mav::CrcStatus::not_checked
                               : mav::crc_ok(*frame, entry->crc_extra) ? mav::CrcStatus::good
                                                                       : mav::CrcStatus::bad;
    check(seen.crc == crc, "a delivered frame has the wrong CRC status");
    check(entry || options.deliver_unknown, "an unknown message was delivered without being asked for");
    check(crc != mav::CrcStatus::bad || options.deliver_bad_crc, "a bad CRC was delivered without being asked for");
    bad += crc == mav::CrcStatus::bad;

    // Taken apart and put together, it is the same frame.
    std::array<std::byte, mav::max_frame_size> joined{};
    const std::size_t joined_size = mav::join_frame(mav::split_frame(*frame), joined);
    check(joined_size == seen.bytes.size() && std::equal(seen.bytes.begin(), seen.bytes.end(), joined.begin()),
          "split and join change the frame");

    using Status = mav::SignatureStatus;
    if (!signing || crc == mav::CrcStatus::bad) {
      check(seen.signature == Status::not_checked, "a signature was checked that should not have been");
    } else {
      check(seen.signature != Status::not_checked, "a signature was not checked");
      check((seen.signature == Status::unsigned_frame) == !frame->is_signed(), "signed and unsigned frames mixed up");
    }

    if (crc == mav::CrcStatus::good) {
      check_message(*frame);
    }
    if (crc != mav::CrcStatus::bad) {
      tracker.note(*frame);
      const unsigned link = frame->sequence() % 8;
      const mav::LinkMask to = router.route(*frame, entry, link);
      check((to & ~all_links) == 0 && (to & (mav::LinkMask{1} << link)) == 0, "the router chose a link it must not");
      if (frame->compat_flags() & 1) {
        router.tick();
      }
    }
  }
  check(whole.stats.frames == whole.seen.size(), "the frame counter is wrong");
  check(whole.stats.v1_frames == old_frames && (options.mavlink1 || old_frames == 0),
        "the MAVLink 1 counter is wrong, or such a frame was delivered without being asked for");
  totals.v1_frames += old_frames;
  check(whole.stats.crc_errors >= bad && (options.deliver_bad_crc ? whole.stats.crc_errors == bad : bad == 0),
        "the CRC error counter is wrong");
  check(tracker.total().received == whole.seen.size() - bad && tracker.senders().size() <= 4,
        "the sequence tracker lost count of the frames");
  check(whole.stats.skipped_bytes + delivered == stream.size(), "the bytes are not all accounted for");
}

std::vector<std::uint8_t> read_file(const char* path) {
  std::vector<std::uint8_t> data;
  if (std::FILE* file = std::fopen(path, "rb")) {
    std::uint8_t block[4096];
    for (std::size_t n; (n = std::fread(block, 1, sizeof block, file)) != 0;) {
      data.insert(data.end(), block, block + n);
    }
    std::fclose(file);
  } else {
    std::fprintf(stderr, "fuzz: cannot read %s\n", path);
    std::exit(2);
  }
  return data;
}

int run_random(unsigned long count, std::uint64_t state) {
  std::vector<std::uint8_t> data;
  for (unsigned long i = 0; i < count; ++i) {
    const auto next = [&] {
      state ^= state << 13;
      state ^= state >> 7;
      state ^= state << 17;
      return state;
    };
    data.resize(next() % 600);
    for (std::uint8_t& b : data) {
      // Small values often: they are lengths and choices as much as data.
      const std::uint64_t r = next();
      b = static_cast<std::uint8_t>((r >> 40) % 4 == 0 ? (r >> 8) % 24 : r >> 8);
    }
    run(data);
  }
  std::printf(
      "fuzz: %lu random inputs, %lu stream bytes, %lu frames delivered (%lu of them MAVLink 1), %lu messages decoded "
      "and encoded again (%lu also as MAVLink 1), %lu good signatures; no check failed\n",
      count, totals.stream_bytes, totals.frames, totals.v1_frames, totals.messages, totals.v1_messages,
      totals.good_signatures);
  return 0;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  run({data, size});
  return 0;
}

int main(int argc, char** argv) {
  if (argc >= 3 && std::string_view{argv[1]} == "--random") {
    return run_random(std::strtoul(argv[2], nullptr, 10), argc > 3 ? std::strtoull(argv[3], nullptr, 10) : 20261211);
  }
  if (argc < 2) {
    std::fprintf(stderr, "usage: fuzz <file>... | fuzz --random <count> [seed]\n");
    return 2;
  }
  for (int i = 1; i < argc; ++i) {
    const std::vector<std::uint8_t> data = read_file(argv[i]);
    run(data);
  }
  return 0;
}
