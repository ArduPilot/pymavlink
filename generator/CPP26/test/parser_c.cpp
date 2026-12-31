// Run-time test of the parser on random noisy streams, with the C parser alongside.
//
// A stream is a run of frames packed by the C library, MAVLink 2 and MAVLink 1 mixed, with
// garbage between them, some of them damaged and some cut short. For each stream:
//  - our parser must find exactly what a plain scan of the whole stream finds (see
//    reference_scan), however the stream is cut into chunks, and nothing with a bad CRC;
//  - every undamaged frame must be found, unless something that starts earlier overlaps it:
//    a valid frame (a cut frame is now and then completed by the bytes that follow it with a
//    CRC that fits by chance), or something the parser passes over whole because it ends
//    right before a start byte: garbage that looks like a frame of an unknown message, or
//    what looks like a frame of a known one, fails its check and comes right after a frame;
//  - every frame the C parser accepts must be among ours, with the same exception.
// The C parser may miss frames that follow garbage (it skips the claimed length of a false
// start); how many is printed for information.
//
// Some frames are tunnels: a frame of a message that is not in the table, with a whole frame
// of a known message as its payload. A second kind of stream has no garbage and no damage;
// there the parser is in step with the sender and must never find a frame inside a tunnel.
#include <common/mavlink.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <vector>

#include "common.hpp"
#include "mav/entry.hpp"
#include "mav/parser.hpp"
#include "mav/raw.hpp"

namespace {

using Bytes = std::vector<std::uint8_t>;

struct Random {
  std::uint64_t state = 0x2545f4914f6cdd1d;

  std::uint64_t next() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
  }
  std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(next() % n); }
  std::uint32_t id() { return below(3) == 0 ? static_cast<std::uint32_t>(next()) : below(256); }
};

// One frame in three is MAVLink 1, which has one byte for a system ID.
Bytes random_frame(Random& r) {
  mavlink_message_t m{};
  const bool v1 = r.below(3) == 0;
  const auto id = [&] { return v1 ? r.below(256) : r.id(); };
  mavlink_status_t* const status = mavlink_get_channel_status(MAVLINK_COMM_0);
  status->flags =
      v1 ? (status->flags | MAVLINK_STATUS_FLAG_OUT_MAVLINK1) : (status->flags & ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
  const std::uint32_t sys = id();
  const std::uint8_t comp = static_cast<std::uint8_t>(r.next());
  char text[50];
  for (char& c : text) {
    c = static_cast<char>(r.below(4) == 0 ? 0 : r.next());
  }
  switch (r.below(5)) {
    case 0:
      mavlink_msg_heartbeat_pack(sys, comp, &m, r.next(), r.next(), r.next(), r.next(), r.next());
      break;
    case 1:
      mavlink_msg_timesync_pack(sys, comp, &m, r.next(), r.below(2) ? 0 : r.next(), id(), r.next());
      break;
    case 2:
      mavlink_msg_param_set_pack(sys, comp, &m, id(), r.next(), text, 1.5f, r.next());
      break;
    case 3: {
      const float q[4] = {0, 0, r.below(2) ? 0.0f : 1.0f, 0};
      mavlink_msg_attitude_quaternion_pack(sys, comp, &m, r.next(), 1, 0, 0, 0, 0.1f, 0.2f, 0.3f, q);
      break;
    }
    default:
      mavlink_msg_statustext_pack(sys, comp, &m, r.next(), text, r.next(), r.next());
      break;
  }
  Bytes bytes(MAVLINK_MAX_PACKET_LEN);
  bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &m));
  return bytes;
}

// A frame of a message that no table has, carrying `inner` as its payload.
Bytes tunnel_frame(Random& r, const Bytes& inner) {
  std::array<std::byte, mav::max_frame_size> out{};
  const mav::MessageId unknown{0xf00000 + r.below(1000)};
  const std::size_t size =
      mav::encode_raw(unknown, static_cast<std::uint8_t>(r.next()), std::as_bytes(std::span(inner)),
                      {r.id(), static_cast<std::uint8_t>(r.next())}, static_cast<std::uint8_t>(r.next()), out);
  const auto* bytes = reinterpret_cast<const std::uint8_t*>(out.data());
  return Bytes(bytes, bytes + size);
}

struct Span {
  std::size_t at;
  std::size_t size;
};

struct Stream {
  Bytes bytes;
  std::vector<Span> intact;      // where the undamaged frames are, in order
  std::vector<Bytes> tunnelled;  // the frames that are the payload of a tunnel
};

Stream random_stream(Random& r) {
  Stream s;
  const auto garbage = [&](std::uint32_t max) {
    for (std::uint32_t n = r.below(max + 1); n > 0; --n) {
      // Start bytes are common in the garbage, to provoke false starts.
      s.bytes.push_back(r.below(4) == 0 ? (r.below(3) == 0 ? 0xfe : 0xfd) : static_cast<std::uint8_t>(r.next()));
    }
  };
  for (std::uint32_t n = 1 + r.below(30); n > 0; --n) {
    if (r.below(3) == 0) {
      garbage(40);
    }
    Bytes frame = random_frame(r);
    if (frame.size() <= 255 && r.below(8) == 0) {
      // Not counted as undamaged: whether its payload is searched depends on what follows.
      const Bytes tunnel = tunnel_frame(r, frame);
      s.tunnelled.push_back(frame);
      s.bytes.insert(s.bytes.end(), tunnel.begin(), tunnel.end());
      continue;
    }
    switch (r.below(10)) {
      case 0:
        frame[r.below(frame.size())] ^= static_cast<std::uint8_t>(1 + r.below(255));
        break;  // damaged
      case 1:   // cut short
        frame.resize(r.below(frame.size()));
        // Followed by a byte that is not a start byte. Otherwise a frame cut by one byte whose
        // last CRC byte is a start byte is completed by the next frame's start byte, and that
        // next frame, though undamaged, is rightly not found.
        frame.push_back(0);
        break;
      default:
        s.intact.push_back({s.bytes.size(), frame.size()});
        break;
    }
    s.bytes.insert(s.bytes.end(), frame.begin(), frame.end());
  }
  garbage(10);
  return s;
}

// Frames and tunnels one after another, nothing else: what a sender puts on a clean link.
// `intact` lists the frames that are not inside a tunnel.
Stream clean_stream(Random& r) {
  Stream s;
  for (std::uint32_t n = 1 + r.below(30); n > 0; --n) {
    Bytes frame = random_frame(r);
    if (frame.size() <= 255 && r.below(3) == 0) {
      frame = tunnel_frame(r, frame);
    } else {
      s.intact.push_back({s.bytes.size(), frame.size()});
    }
    s.bytes.insert(s.bytes.end(), frame.begin(), frame.end());
  }
  return s;
}

constexpr mav::Table table{mavlink::common::entries()};

// Our parser over `stream`, fed in chunks of random size up to `max_chunk`.
std::vector<Bytes> parse_ours(const Bytes& stream, Random& r, std::size_t max_chunk, bool& all_good) {
  std::vector<Bytes> frames;
  mav::Parser parser{table};
  const auto on_frame = [&](const mav::Received& received) {
    all_good = all_good && received.crc == mav::CrcStatus::good && received.entry != nullptr;
    const auto b = received.frame.bytes();
    frames.emplace_back(reinterpret_cast<const std::uint8_t*>(b.data()),
                        reinterpret_cast<const std::uint8_t*>(b.data()) + b.size());
  };
  std::size_t at = 0;
  while (at < stream.size()) {
    const std::size_t n = std::min<std::size_t>(1 + r.below(max_chunk), stream.size() - at);
    parser.feed(std::as_bytes(std::span(stream.data() + at, n)), on_frame);
    at += n;
  }
  parser.flush(on_frame);  // the stream is over
  return frames;
}

std::vector<Bytes> parse_c(const Bytes& stream) {
  std::vector<Bytes> frames;
  mavlink_message_t m{};
  mavlink_status_t status{};
  mavlink_reset_channel_status(MAVLINK_COMM_2);
  for (std::uint8_t byte : stream) {
    if (mavlink_parse_char(MAVLINK_COMM_2, byte, &m, &status)) {
      Bytes bytes(MAVLINK_MAX_PACKET_LEN);
      bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &m));
      frames.push_back(bytes);
    }
  }
  return frames;
}

// What the parser is specified to find, written as simply as possible: go through the stream,
// at each start byte take the frame if it is complete, known and has a good CRC; pass over
// it if it is complete, followed by a start byte or by the end of the stream, and either
// unknown or right behind a frame that was taken or passed over; otherwise move on by one
// byte. And pass over a known one that fails its check, whatever follows it, while the
// bytes so checked and then searched, less those of the frames taken, are noise_limit or
// more. What was passed over goes into `passed`.
std::vector<Span> reference_scan(const Bytes& stream, std::vector<Span>& passed) {
  std::vector<Span> found;
  const auto bytes = std::as_bytes(std::span(stream));
  std::size_t at = 0;
  bool in_step = true;     // nothing was given up as noise since the last frame
  std::size_t wasted = 0;  // bytes checked in vain, less those of the frames found
  while (at < bytes.size()) {
    std::size_t size = 0;
    if (stream[at] == mav::magic_v2 && at + 3 <= bytes.size() && (stream[at + 2] & ~mav::iflag_known) == 0) {
      size = mav::header_layout(stream[at + 2]).payload + stream[at + 1] + mav::crc_size +
             ((stream[at + 2] & mav::iflag_signed) ? mav::signature_size : 0);
    } else if (stream[at] == mav::magic_v1 && at + 2 <= bytes.size()) {
      size = mav::header_size_v1 + stream[at + 1] + mav::crc_size;
    }
    if (size != 0 && at + size <= bytes.size()) {
      const mav::FrameView frame = *mav::FrameView::from(bytes.subspan(at, size));
      const mav::Entry* entry = table.find(frame.message_id());
      mav::Crc crc;
      crc.add(frame.crc_input());
      if (entry != nullptr && (crc.add(entry->crc_extra), crc.value() == frame.crc())) {
        found.push_back({at, size});
        at += size;
        in_step = true;
        wasted -= std::min(wasted, mav::Parser::noise_per_frame_byte * size);
        continue;
      }
      const std::size_t end = at + size;
      const bool frame_follows = end == stream.size() || stream[end] == mav::magic_v2 || stream[end] == mav::magic_v1;
      const bool no_more_searching = entry != nullptr && wasted >= mav::Parser::noise_limit;
      if (no_more_searching || ((entry == nullptr || in_step) && frame_follows)) {
        passed.push_back({at, size});
        at += size;
        in_step = true;
        continue;
      }
      if (entry != nullptr) {
        wasted += size;  // checked, and now searched
      }
    }
    ++at;
    in_step = false;
  }
  return found;
}

Bytes cut(const Bytes& stream, Span s) { return Bytes(stream.begin() + s.at, stream.begin() + s.at + s.size); }

// True if `part` appears in `whole` in the same order (not necessarily adjacent).
bool is_subsequence(const std::vector<Bytes>& part, const std::vector<Bytes>& whole) {
  std::size_t at = 0;
  for (const Bytes& frame : part) {
    while (at < whole.size() && whole[at] != frame) {
      ++at;
    }
    if (at++ >= whole.size()) {
      return false;
    }
  }
  return true;
}

}  // namespace

int main() {
  Random r;
  int failures = 0;
  long intact = 0, found = 0, found_v1 = 0, found_by_c = 0;
  const auto expect = [&](bool ok, const char* what, int round) {
    if (!ok && ++failures <= 20) {
      std::printf("FAIL round %d: %s\n", round, what);
    }
  };

  long overlapped = 0, passed_over = 0;
  for (int round = 0; round < 20000; ++round) {
    const Stream s = random_stream(r);
    bool all_good = true;
    const std::vector<Bytes> whole = parse_ours(s.bytes, r, 1u << 20, all_good);
    const std::vector<Bytes> small = parse_ours(s.bytes, r, 7, all_good);
    const std::vector<Bytes> medium = parse_ours(s.bytes, r, 300, all_good);
    const std::vector<Bytes> by_byte = parse_ours(s.bytes, r, 1, all_good);
    std::vector<Bytes> c = parse_c(s.bytes);

    std::vector<Span> passed;
    const std::vector<Span> reference = reference_scan(s.bytes, passed);
    std::vector<Bytes> expected;
    for (Span f : reference) {
      expected.push_back(cut(s.bytes, f));
    }
    expect(all_good, "delivered a frame that is not known and CRC-good", round);
    expect(whole == expected, "frames differ from the reference scan", round);
    expect(small == whole && medium == whole && by_byte == whole, "frames depend on the chunking", round);

    for (Span sent : s.intact) {
      bool found_it = false;
      bool excused = false;
      bool under_unknown = false;
      for (Span f : reference) {
        found_it = found_it || (f.at == sent.at && f.size == sent.size);
        excused = excused || (f.at < sent.at && f.at + f.size > sent.at);
      }
      for (Span f : passed) {
        under_unknown = under_unknown || (f.at < sent.at && f.at + f.size > sent.at);
      }
      expect(found_it || excused || under_unknown, "an undamaged frame was not found", round);
      if (!found_it) {
        ++(excused ? overlapped : passed_over);
        std::erase(c, cut(s.bytes, sent));  // the C parser may have found this one
      }
    }
    // The C parser, thrown out of step by garbage, may start again inside a tunnel that we
    // passed over.
    for (const Bytes& inner : s.tunnelled) {
      if (std::find(whole.begin(), whole.end(), inner) == whole.end()) {
        std::erase(c, inner);
      }
    }
    expect(is_subsequence(c, whole), "the C parser found a frame that we did not", round);

    intact += static_cast<long>(s.intact.size());
    found += static_cast<long>(whole.size());
    found_v1 += std::count_if(whole.begin(), whole.end(), [](const Bytes& f) { return f[0] == mav::magic_v1; });
    found_by_c += static_cast<long>(c.size());
  }
  std::printf(
      "noisy streams: %ld undamaged frames sent, %ld of them overlapped by a chance frame, %ld under something that "
      "was passed over whole; found: ours %ld (%ld of them MAVLink 1), C parser %ld; %d failures\n",
      intact, overlapped, passed_over, found, found_v1, found_by_c, failures);

  // Clean streams: exactly the frames outside the tunnels, however the stream is cut.
  long outside = 0, tunnels = 0;
  for (int round = 0; round < 20000; ++round) {
    const Stream s = clean_stream(r);
    std::vector<Bytes> expected;
    for (Span f : s.intact) {
      expected.push_back(cut(s.bytes, f));
    }
    bool all_good = true;
    const std::vector<Bytes> whole = parse_ours(s.bytes, r, 1u << 20, all_good);
    expect(all_good && whole == expected, "a clean stream gave other frames than those outside its tunnels", round);
    for (const std::size_t max_chunk : {1u, 7u, 300u}) {
      expect(parse_ours(s.bytes, r, max_chunk, all_good) == expected, "a clean stream depends on the chunking", round);
    }
    std::vector<Span> passed;
    reference_scan(s.bytes, passed);
    outside += static_cast<long>(expected.size());
    tunnels += static_cast<long>(passed.size());
  }
  std::printf("clean streams: %ld frames found, none of those inside %ld tunnels; %d failures in all\n", outside,
              tunnels, failures);
  return failures != 0;
}
