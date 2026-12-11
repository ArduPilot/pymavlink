// Run-time test of the parser on random noisy streams, with the C parser alongside.
//
// A stream is a run of frames packed by the C library, with garbage between them, some of
// them damaged and some cut short. For each stream:
//  - our parser must find exactly what a plain scan of the whole stream finds (see
//    reference_scan), however the stream is cut into chunks, and nothing with a bad CRC;
//  - every undamaged frame must be found, unless a valid frame that starts earlier overlaps
//    it. That happens: a cut frame is now and then completed by the bytes that follow it with
//    a CRC that fits by chance;
//  - every frame the C parser accepts must be among ours, with the same exception.
// The C parser may miss frames that follow garbage (it skips the claimed length of a false
// start); how many is printed for information.
#include <common/mavlink.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <vector>

#include "common_sample.hpp"
#include "mav/entry.hpp"
#include "mav/parser.hpp"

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

Bytes random_frame(Random& r) {
  mavlink_message_t m{};
  const std::uint32_t sys = r.id();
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
      mavlink_msg_timesync_pack(sys, comp, &m, r.next(), r.below(2) ? 0 : r.next(), r.id(), r.next());
      break;
    case 2:
      mavlink_msg_param_set_pack(sys, comp, &m, r.id(), r.next(), text, 1.5f, r.next());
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

struct Span {
  std::size_t at;
  std::size_t size;
};

struct Stream {
  Bytes bytes;
  std::vector<Span> intact;  // where the undamaged frames are, in order
};

Stream random_stream(Random& r) {
  Stream s;
  const auto garbage = [&](std::uint32_t max) {
    for (std::uint32_t n = r.below(max + 1); n > 0; --n) {
      // Start bytes are common in the garbage, to provoke false starts.
      s.bytes.push_back(r.below(4) == 0 ? 0xfd : static_cast<std::uint8_t>(r.next()));
    }
  };
  for (std::uint32_t n = 1 + r.below(30); n > 0; --n) {
    if (r.below(3) == 0) {
      garbage(40);
    }
    Bytes frame = random_frame(r);
    switch (r.below(10)) {
      case 0:
        frame[r.below(frame.size())] ^= static_cast<std::uint8_t>(1 + r.below(255));
        break;  // damaged
      case 1:   // cut short
        frame.resize(r.below(frame.size()));
        // Followed by a byte that is not a start byte. Otherwise a frame cut by one byte whose
        // last CRC byte is 0xfd is completed by the next frame's start byte, and that next
        // frame, though undamaged, is rightly not found.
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

constexpr mav::Table table{mav::dialect_entries<^^mavlink::common>};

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
// at each start byte take the frame if it is complete, known and has a good CRC, otherwise
// move on by one byte.
std::vector<Span> reference_scan(const Bytes& stream) {
  std::vector<Span> found;
  const auto bytes = std::as_bytes(std::span(stream));
  std::size_t at = 0;
  while (at < bytes.size()) {
    std::size_t size = 0;
    if (stream[at] == mav::magic_v2 && at + 3 <= bytes.size() && (stream[at + 2] & ~mav::iflag_known) == 0) {
      size = mav::header_layout(stream[at + 2]).payload + stream[at + 1] + mav::crc_size +
             ((stream[at + 2] & mav::iflag_signed) ? mav::signature_size : 0);
    }
    if (size != 0 && at + size <= bytes.size()) {
      const mav::FrameView frame = *mav::FrameView::from(bytes.subspan(at, size));
      const mav::Entry* entry = table.find(frame.message_id());
      mav::Crc crc;
      crc.add(frame.crc_input());
      if (entry != nullptr && (crc.add(entry->crc_extra), crc.value() == frame.crc())) {
        found.push_back({at, size});
        at += size;
        continue;
      }
    }
    ++at;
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
  long intact = 0, found = 0, found_by_c = 0;
  const auto expect = [&](bool ok, const char* what, int round) {
    if (!ok && ++failures <= 20) {
      std::printf("FAIL round %d: %s\n", round, what);
    }
  };

  long overlapped = 0;
  for (int round = 0; round < 20000; ++round) {
    const Stream s = random_stream(r);
    bool all_good = true;
    const std::vector<Bytes> whole = parse_ours(s.bytes, r, 1u << 20, all_good);
    const std::vector<Bytes> small = parse_ours(s.bytes, r, 7, all_good);
    const std::vector<Bytes> medium = parse_ours(s.bytes, r, 300, all_good);
    const std::vector<Bytes> by_byte = parse_ours(s.bytes, r, 1, all_good);
    std::vector<Bytes> c = parse_c(s.bytes);

    const std::vector<Span> reference = reference_scan(s.bytes);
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
      for (Span f : reference) {
        found_it = found_it || (f.at == sent.at && f.size == sent.size);
        excused = excused || (f.at < sent.at && f.at + f.size > sent.at);
      }
      expect(found_it || excused, "an undamaged frame was not found", round);
      if (!found_it) {
        ++overlapped;
        std::erase(c, cut(s.bytes, sent));  // the C parser may have found this one
      }
    }
    expect(is_subsequence(c, whole), "the C parser found a frame that we did not", round);

    intact += static_cast<long>(s.intact.size());
    found += static_cast<long>(whole.size());
    found_by_c += static_cast<long>(c.size());
  }
  std::printf(
      "%ld undamaged frames sent, %ld of them overlapped by a chance frame; found: ours %ld, C parser %ld; "
      "%d failures\n",
      intact, overlapped, found, found_by_c, failures);
  return failures != 0;
}
