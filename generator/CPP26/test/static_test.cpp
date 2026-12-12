// Compile-time tests. If this file compiles, they pass.
#include <array>
#include <cstddef>
#include <meta>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

#include "common.hpp"
#include "mav/check.hpp"
#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/features.hpp"
#include "mav/param.hpp"
#include "mav/parser.hpp"
#include "mav/raw.hpp"
#include "mav/router.hpp"
#include "mav/sequence.hpp"
#include "mav/sha256.hpp"
#include "mav/signing.hpp"
#include "mav/text.hpp"
#include "mav/visit.hpp"

namespace {

using namespace mavlink::common;
using namespace mavlink::common::msg;

// The annotations agree with what reflection derives from the structs.
template <class M>
constexpr bool annotations_ok =
    mav::check::layout_matches<M>() && mav::check::crc_extra<M>() == mav::message_info<M>.crc_extra;

static_assert(annotations_ok<HEARTBEAT>);
static_assert(annotations_ok<PARAM_SET>);
static_assert(annotations_ok<ATTITUDE_QUATERNION>);
static_assert(annotations_ok<TIMESYNC>);
static_assert(annotations_ok<STATUSTEXT>);

struct Encoded {
  std::array<std::byte, mav::max_frame_size> bytes{};
  std::size_t size = 0;

  constexpr mav::FrameView frame() const {
    return *mav::FrameView::from(std::span<const std::byte>(bytes).first(size));
  }
};

template <class M>
constexpr Encoded encode(const M& msg, mav::Address from = {1, 1}) {
  Encoded e;
  e.size = mav::encode(msg, from, 7, e.bytes);
  return e;
}

// encode -> decode gives the message back, and the CRC holds.
template <class M>
constexpr bool round_trips(const M& msg, mav::Address from = {1, 1}) {
  const Encoded e = encode(msg, from);
  const mav::FrameView frame = e.frame();
  const auto decoded = mav::decode<M>(frame);
  return e.size != 0 && mav::crc_ok(frame, mav::message_info<M>.crc_extra) && decoded &&
         mav::check::equal(*decoded, msg);
}

constexpr HEARTBEAT heartbeat{
    .type = MAV_TYPE::QUADROTOR,
    .autopilot = MAV_AUTOPILOT::PX4,
    .base_mode = MAV_MODE_FLAG::SAFETY_ARMED,
    .custom_mode = 0x01020304,
    .system_status = MAV_STATE::ACTIVE,
    .mavlink_version = 3,
};
static_assert(round_trips(heartbeat));
static_assert(encode(heartbeat).size == 10 + 9 + 2);
static_assert(encode(heartbeat).frame().sequence() == 7);
static_assert(encode(heartbeat).frame().message_id() == mav::id_of<HEARTBEAT>);

// Exact bytes, as the C library produces them on a little-endian host. A round trip alone
// would not notice a byte order that is wrong in both directions.
template <class M, std::size_t N>
constexpr bool encodes_to(const M& msg, const std::array<unsigned char, N>& expected) {
  const Encoded e = encode(msg);
  if (e.size != N) {
    return false;
  }
  for (std::size_t i = 0; i < N; ++i) {
    if (e.bytes[i] != static_cast<std::byte>(expected[i])) {
      return false;
    }
  }
  return true;
}
static_assert(encodes_to(heartbeat,
                         std::to_array<unsigned char>({0xfd, 0x09, 0x00, 0x00, 0x07, 0x01, 0x01, 0x00, 0x00, 0x00, 0x04,
                                                       0x03, 0x02, 0x01, 0x02, 0x0c, 0x80, 0x04, 0x03, 0xba, 0xd0})));
static_assert(encodes_to(
    ATTITUDE_QUATERNION{.time_boot_ms = 0x0a0b0c0d, .q1 = 1.0f, .q4 = -0.5f, .repr_offset_q = {0, 0, 0, 2.5f}},
    std::to_array<unsigned char>({0xfd, 0x30, 0x00, 0x00, 0x07, 0x01, 0x01, 0x1f, 0x00, 0x00, 0x0d, 0x0c,
                                  0x0b, 0x0a, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                  0x00, 0x00, 0x00, 0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x40, 0x18, 0x87})));
static_assert(encodes_to(TIMESYNC{.tc1 = -2, .ts1 = 0x0102030405060708, .target_system = 100000, .target_component = 9},
                         std::to_array<unsigned char>({0xfd, 0x12, 0x04, 0x00, 0x07, 0x01, 0x01, 0x6f, 0x00,
                                                       0x00, 0xa0, 0x86, 0x01, 0x00, 0xfe, 0xff, 0xff, 0xff,
                                                       0xff, 0xff, 0xff, 0xff, 0x08, 0x07, 0x06, 0x05, 0x04,
                                                       0x03, 0x02, 0x01, 0xff, 0x09, 0xb0, 0x32})));

// Zero truncation on encode: trailing zeros go, one byte always stays.
static_assert(encode(TIMESYNC{.tc1 = 1, .ts1 = 2, .target_system = 0, .target_component = 0}).frame().payload_size() ==
              9);
static_assert(encode(TIMESYNC{.tc1 = 1, .ts1 = 2, .target_system = 5, .target_component = 0}).frame().payload_size() ==
              17);
static_assert(encode(TIMESYNC{}).frame().payload_size() == 1);
static_assert(round_trips(TIMESYNC{}));
static_assert(round_trips(TIMESYNC{.tc1 = -1, .ts1 = 0x0102030405060708, .target_system = 5, .target_component = 6}));

// Wide IDs: source above 255 widens the header by 3, target above 255 by 4.
constexpr TIMESYNC wide_target{.tc1 = 1, .ts1 = 2, .target_system = 100000, .target_component = 9};
static_assert(round_trips(wide_target));
static_assert(encode(wide_target).frame().incompat_flags() == mav::iflag_target32);
static_assert(encode(wide_target).frame().header_target() == 100000u);
static_assert(encode(wide_target).frame().payload()[16] == std::byte{255});
static_assert(round_trips(heartbeat, {.system = 70000, .component = 2}));
static_assert(encode(heartbeat, {70000, 2}).frame().incompat_flags() == mav::iflag_sysid32);
static_assert(encode(heartbeat, {70000, 2}).frame().system_id() == 70000u);
static_assert(encode(heartbeat, {70000, 2}).frame().component_id() == 2);
static_assert(encode(heartbeat, {70000, 2}).size == 13 + 9 + 2);
static_assert(round_trips(wide_target, {70000, 2}));
static_assert(encode(wide_target, {70000, 2}).size == 17 + 18 + 2);

// Strings.
constexpr STATUSTEXT status_text() {
  STATUSTEXT msg{.severity = MAV_SEVERITY::WARNING, .id = 0x1234, .chunk_seq = 1};
  msg.text.set("hello");
  return msg;
}
static_assert(round_trips(status_text()));
static_assert(status_text().text.view() == "hello");

constexpr bool string_setters() {
  mav::chars<4> s{};
  bool ok = s.set("abcd") && s.view() == "abcd";                    // exactly N: no terminator
  ok = ok && !s.set("abcde") && s.view() == "abcd";                 // cut
  ok = ok && !s.set_z("abcd") && s.view() == "abc";                 // always terminated: N-1
  ok = ok && s.set("a") && s.data[1] == '\0' && s.data[3] == '\0';  // tail zero-filled
  return ok;
}
static_assert(string_setters());

// Arrays, floats and a target that fits one byte.
static_assert(round_trips(ATTITUDE_QUATERNION{
    .time_boot_ms = 5, .q1 = 1.0f, .q4 = -0.5f, .repr_offset_q = {0, 0, 0, 2.5f}}));
constexpr PARAM_SET param_set() {
  PARAM_SET msg{
      .target_system = 255, .target_component = 1, .param_value = 3.25f, .param_type = MAV_PARAM_TYPE::REAL32};
  msg.param_id.set("SIXTEEN_CHARS_ID");
  return msg;
}
static_assert(round_trips(param_set()));
static_assert(encode(param_set()).frame().incompat_flags() == 0);  // 255 fits: no header target

// Decoding into a caller's struct: the same result, and a wrong frame leaves it untouched.
constexpr bool decodes_in_place() {
  TIMESYNC out{.tc1 = 77};
  if (mav::decode(encode(heartbeat).frame(), out) || out.tc1 != 77) {
    return false;
  }
  return mav::decode(encode(wide_target).frame(), out) && mav::check::equal(out, wide_target);
}
static_assert(decodes_in_place());

// Decoding the wrong message is an error, a too-small buffer encodes nothing.
static_assert(!mav::decode<TIMESYNC>(encode(heartbeat).frame()));
constexpr bool small_buffer_is_refused() {
  std::array<std::byte, 20> small{};
  return mav::encode(heartbeat, {1, 1}, 0, small) == 0;
}
static_assert(small_buffer_is_refused());

// The buffer must hold the frame at its longest, signature included; nothing is written
// beyond it. (Here a write beyond the buffer would not compile.)
constexpr bool exact_buffers() {
  std::array<std::byte, 10 + 9 + 2 + 13> out{};
  mav::SigningLink link{{}, 3, 1000};
  const std::span<std::byte> all(out);
  return mav::encode(heartbeat, {1, 1}, 0, all.first(10 + 9 + 2)) == 21 &&
         mav::encode(heartbeat, {1, 1}, 0, all.first(20)) == 0 &&
         mav::encode(heartbeat, {1, 1}, 0, all.first(33), &link) == 0 && link.timestamp == 1000 &&
         mav::encode(heartbeat, {1, 1}, 0, all, &link) == 34 && link.timestamp == 1001;
}
static_assert(exact_buffers());

// A payload that was cut by one byte: the byte that follows it in the frame is the checksum,
// and the field reads as zero all the same.
constexpr bool cut_by_one_byte() {
  HEARTBEAT sent = heartbeat;
  sent.mavlink_version = 0;  // the last byte on the wire
  const Encoded e = encode(sent);
  const auto back = mav::decode<HEARTBEAT>(e.frame());
  return e.frame().payload_size() == 8 && e.bytes[10 + 8] != std::byte{0} && back && back->mavlink_version == 0 &&
         mav::check::equal(*back, sent);
}
static_assert(cut_by_one_byte());

// Entry tables. A dialect's own messages are found by reflecting over its namespace;
// entries() of a generated dialect adds those of the dialects it includes.
static_assert(mav::dialect_entries<^^mavlink::minimal>.size() == 1 &&
              mav::dialect_entries<^^mavlink::minimal>[0].id == mav::id_of<HEARTBEAT>);
constexpr std::span<const mav::Entry> entries = mavlink::common::entries();
static_assert(entries.size() > mav::dialect_entries<^^mavlink::common>.size());
static_assert(std::ranges::is_sorted(entries, {}, &mav::Entry::id) && entries[0].id == mav::id_of<HEARTBEAT>);
static_assert(mav::id_of<STATUSTEXT> == mav::MessageId{253});
static_assert(mav::entries_of<STATUSTEXT, HEARTBEAT>[0].id ==
              mav::id_of<HEARTBEAT>);  // sorted, whatever the order given
static_assert(!mav::entry_of<HEARTBEAT>.has_target_system);
static_assert(mav::entry_of<TIMESYNC>.has_target_system && mav::entry_of<TIMESYNC>.target_system_offset == 16);
static_assert(mav::entry_of<TIMESYNC>.has_target_component && mav::entry_of<TIMESYNC>.target_component_offset == 17);
static_assert(mav::entry_of<PARAM_SET>.crc_extra == 168 && mav::entry_of<PARAM_SET>.max_len == 23);
constexpr mav::Table table{entries};
static_assert(table.find(mav::id_of<TIMESYNC>)->crc_extra == 34);
static_assert(!table.find(mav::MessageId{3}) && !table.find(mav::MessageId{0xffffff}));

// Parser: a stream of three frames with garbage around them gives the same three frames
// wherever the stream is cut in two.
struct Stream {
  std::array<std::byte, 160> bytes{};
  std::size_t size = 0;

  constexpr void add_bytes(std::span<const std::byte> more) {
    for (std::byte b : more) {
      bytes[size++] = b;
    }
  }
  template <class M>
  constexpr void add(const M& msg) {
    const Encoded e = encode(msg);
    add_bytes(std::span<const std::byte>(e.bytes).first(e.size));
  }
};

constexpr Stream noisy_stream() {
  constexpr std::array garbage{std::byte{0x00}, std::byte{0xfd}, std::byte{0x03}, std::byte{0x00}, std::byte{0xfd}};
  Stream s;
  s.add_bytes(garbage);
  s.add(heartbeat);
  s.add(wide_target);
  s.add_bytes(garbage);
  s.add(status_text());
  s.add_bytes(garbage);
  return s;
}

// Feeds the stream as [0, cut) and [cut, size) and returns the message IDs found, packed
// into one number, or 0 if a frame was delivered with anything but a good CRC.
constexpr std::uint64_t ids_when_cut_at(std::size_t cut) {
  const Stream s = noisy_stream();
  const std::span<const std::byte> all(s.bytes.data(), s.size);
  mav::Parser parser{table};
  std::uint64_t ids = 1;
  bool all_good = true;
  const auto on_frame = [&](const mav::Received& r) {
    ids = ids * 1000 + std::to_underlying(r.frame.message_id());
    all_good = all_good && r.crc == mav::CrcStatus::good && r.entry != nullptr;
  };
  parser.feed(all.first(cut), on_frame);
  parser.feed(all.subspan(cut), on_frame);
  return all_good && parser.stats().frames == 3 ? ids : 0;
}

constexpr bool every_cut_gives_the_same_frames() {
  for (std::size_t cut = 0; cut <= noisy_stream().size; ++cut) {
    if (ids_when_cut_at(cut) != 1'000'111'253) {
      return false;
    }
  }
  return true;
}
static_assert(every_cut_gives_the_same_frames());

// SHA-256 against known digests, around the block and padding boundaries.
constexpr bool sha256_is(std::string_view text, std::size_t repeat, std::string_view hex) {
  mav::Sha256 hash;
  for (std::size_t i = 0; i < repeat; ++i) {
    hash.update(std::span<const std::byte>{});  // empty pieces are fine
    for (char c : text) {
      const std::byte b{static_cast<unsigned char>(c)};
      hash.update(std::span<const std::byte>(&b, 1));
    }
  }
  const mav::Sha256::Digest digest = hash.finish();
  constexpr std::string_view digits = "0123456789abcdef";
  for (std::size_t i = 0; i < digest.size(); ++i) {
    const auto value = static_cast<unsigned>(digest[i]);
    if (hex[2 * i] != digits[value >> 4] || hex[2 * i + 1] != digits[value & 15]) {
      return false;
    }
  }
  return hex.size() == 64;
}
static_assert(sha256_is("", 0, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"));
static_assert(sha256_is("abc", 1, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
static_assert(sha256_is("a", 55, "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318"));
static_assert(sha256_is("a", 56, "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a"));
static_assert(sha256_is("a", 64, "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb"));
static_assert(sha256_is("a", 119, "31eba51c313a5c08226adf18d4a359cfdfd8d2e816b13f4af952f7ea6584dcfb"));
static_assert(sha256_is("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq", 1,
                        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"));

// Signing.
constexpr mav::SigningKey test_key() {
  mav::SigningKey key{};
  for (std::size_t i = 0; i < key.size(); ++i) {
    key[i] = static_cast<std::byte>(i * 7 + 1);
  }
  return key;
}

template <class M>
constexpr Encoded encode_signed(const M& msg, mav::SigningLink& link, mav::Address from = {1, 1}) {
  Encoded e;
  e.size = mav::encode(msg, from, 7, e.bytes, &link);
  return e;
}

// A SigningLink is the caller's to save and read back: a key, a link ID and a timestamp, and
// nothing that belongs to one build of the program, like a pointer to a function.
static_assert(std::is_trivially_copyable_v<mav::SigningLink> && std::is_aggregate_v<mav::SigningLink>);
static_assert(std::meta::nonstatic_data_members_of(^^mav::SigningLink, std::meta::access_context::unchecked()).size() ==
              3);

constexpr bool signing_works() {
  using enum mav::SignatureStatus;
  mav::SigningLink sender{test_key(), 3, 1000};
  mav::SigningLink receiver{test_key(), 0, 900};
  mav::SigningStreams<2> streams;

  const Encoded first = encode_signed(heartbeat, sender);
  bool ok = first.size == 10 + 9 + 2 + 13 && first.frame().is_signed() && sender.timestamp == 1001;
  ok = ok && first.frame().signature_link_id() == 3 && first.frame().signature_timestamp() == 1000;
  ok = ok && mav::crc_ok(first.frame(), mav::message_info<HEARTBEAT>.crc_extra);  // the flag is under the CRC
  ok = ok && mav::decode<HEARTBEAT>(first.frame()).has_value();

  ok = ok && streams.verify(first.frame(), receiver) == good;
  ok = ok && receiver.timestamp == 1000;                           // moved up to the sender's
  ok = ok && streams.verify(first.frame(), receiver) == replayed;  // the same frame again
  ok = ok && streams.verify(encode_signed(heartbeat, sender).frame(), receiver) == good;
  ok = ok && streams.verify(encode(heartbeat).frame(), receiver) == unsigned_frame;

  // One altered payload byte, and another key.
  Encoded altered = encode_signed(heartbeat, sender);
  altered.bytes[12] ^= std::byte{1};
  ok = ok && streams.verify(altered.frame(), receiver) == bad;
  mav::SigningLink stranger{{}, 3, 5000};
  ok = ok && streams.verify(encode_signed(heartbeat, stranger).frame(), receiver) == bad;

  // A sender not seen before: refused if far behind our time, or if the table is full.
  receiver.timestamp = 100'000'000;
  mav::SigningLink late{test_key(), 9, 100'000'000 - 6'000'001};
  ok = ok && streams.verify(encode_signed(heartbeat, late).frame(), receiver) == too_old;
  mav::SigningLink second{test_key(), 4, 100'000'000};
  mav::SigningLink third{test_key(), 5, 100'000'000};
  mav::SigningLink fourth{test_key(), 6, 100'000'000};
  ok = ok && streams.verify(encode_signed(heartbeat, second).frame(), receiver) == good && streams.size() == 2;
  // The table is full. The first sender has been silent for over a minute: the third takes
  // its place, and what the first sent stays refused. The fourth finds nobody to replace.
  ok = ok && streams.verify(encode_signed(heartbeat, third).frame(), receiver) == good && streams.size() == 2;
  ok = ok && streams.verify(first.frame(), receiver) == too_old;
  ok = ok && streams.verify(encode_signed(heartbeat, fourth).frame(), receiver) == too_many_senders;
  ok = ok && streams.verify(encode_signed(heartbeat, second).frame(), receiver) == good;  // still known
  return ok;
}
static_assert(signing_works());

// The two delivery options of the parser. Three frames in a row: a known message, the same
// with one payload bit flipped (bad CRC), and one whose message ID is not in the table.
struct Seen {
  std::size_t frames = 0, good = 0, bad = 0, unknown = 0;
  std::uint32_t skipped = 0;
  constexpr bool operator==(const Seen&) const = default;
};

constexpr Seen parse_three(mav::ParserOptions options) {
  constexpr mav::Table small{mav::entries_of<HEARTBEAT>};  // TIMESYNC is unknown to it
  std::array<std::byte, 3 * mav::max_frame_size> stream{};
  std::size_t size = 0;
  const auto append = [&](const Encoded& e, bool damage) {
    std::copy_n(e.bytes.begin(), e.size, stream.begin() + size);
    if (damage) {
      stream[size + 12] ^= std::byte{0x40};
    }
    size += e.size;
  };
  append(encode(heartbeat), false);
  append(encode(heartbeat), true);
  append(encode(TIMESYNC{.tc1 = 3, .ts1 = 4}), false);
  append(encode(heartbeat), false);

  Seen seen;
  mav::Parser parser{small, options};
  const auto on_frame = [&](const mav::Received& r) {
    ++seen.frames;
    seen.good += r.crc == mav::CrcStatus::good && r.entry != nullptr;
    seen.bad += r.crc == mav::CrcStatus::bad && r.entry != nullptr;
    seen.unknown += r.crc == mav::CrcStatus::not_checked && r.entry == nullptr;
  };
  parser.feed(std::span<const std::byte>(stream).first(size), on_frame);
  parser.flush(on_frame);
  seen.skipped = parser.stats().skipped_bytes;
  return seen;
}
constexpr std::uint32_t heartbeat_frame = 10 + 9 + 2;
constexpr std::uint32_t timesync_frame = 10 + 9 + 2;  // tc1 and one byte of ts1 survive trimming
static_assert(encode(TIMESYNC{.tc1 = 3, .ts1 = 4}).size == timesync_frame);
// By default only the two good frames: the damaged one is searched, the unknown one passed over.
static_assert(parse_three({}) == Seen{2, 2, 0, 0, heartbeat_frame + timesync_frame});
static_assert(parse_three({.deliver_unknown = true}) == Seen{3, 2, 0, 1, heartbeat_frame});
static_assert(parse_three({.deliver_bad_crc = true}) == Seen{3, 2, 1, 0, timesync_frame});
static_assert(parse_three({.deliver_unknown = true, .deliver_bad_crc = true}) == Seen{4, 2, 1, 1, 0});

// The receiving side of a link with a key: every frame is delivered with what its signature
// check found.
constexpr bool receiver_checks_signatures() {
  using enum mav::SignatureStatus;
  constexpr mav::Table small{mav::entries_of<HEARTBEAT>};
  mav::SigningLink sender{test_key(), 3, 1000};
  mav::SigningLink stranger{{}, 3, 1000};
  mav::SigningLink ours{test_key(), 0, 1000};
  mav::Receiver<4> receiver{small, &ours, {.deliver_unknown = true, .deliver_bad_crc = true}};

  mav::SignatureStatus last{};
  std::size_t frames = 0;
  const auto feed = [&](Encoded e, bool damage = false) {
    if (damage) {
      e.bytes[12] ^= std::byte{0x40};
    }
    receiver.feed(std::span<const std::byte>(e.bytes).first(e.size), [&](const mav::Received& r) {
      last = r.signature;
      ++frames;
    });
    return last;
  };
  const Encoded first = encode_signed(heartbeat, sender);
  bool ok = feed(first) == good && feed(first) == replayed;
  ok = ok && feed(encode(heartbeat)) == unsigned_frame;
  ok = ok && feed(encode_signed(heartbeat, stranger)) == bad;
  ok = ok && feed(encode_signed(heartbeat, sender), true) == not_checked;  // bad CRC: not looked at
  ok = ok && feed(encode_signed(TIMESYNC{.tc1 = 3}, sender)) == good;      // unknown message, good signature
  ok = ok && feed(encode_signed(TIMESYNC{.tc1 = 3}, stranger)) == bad;
  ok = ok && frames == 7 && ours.timestamp == 1002;

  // Without a key nothing is checked.
  mav::Receiver<> open{small};
  open.feed(std::span<const std::byte>(first.bytes).first(first.size),
            [&](const mav::Received& r) { last = r.signature; });
  return ok && last == not_checked;
}
static_assert(receiver_checks_signatures());

// A timestamp has 48 bits and all of them count, the highest too.
constexpr bool signing_uses_all_48_bits() {
  using enum mav::SignatureStatus;
  constexpr std::uint64_t late = 0xa1b2'c3d4'e5f6, top_byte = std::uint64_t{1} << 40;
  mav::SigningLink sender{test_key(), 3, late};
  mav::SigningLink receiver{test_key(), 0, late};
  mav::SigningStreams<2> streams;
  const Encoded first = encode_signed(heartbeat, sender);
  bool ok = first.frame().signature_timestamp() == late && streams.verify(first.frame(), receiver) == good;
  ok = ok && streams.verify(first.frame(), receiver) == replayed && receiver.timestamp == late;
  // Senders that differ from that in the highest byte only: one behind, one ahead.
  mav::SigningLink behind{test_key(), 4, late - top_byte};
  ok = ok && streams.verify(encode_signed(heartbeat, behind).frame(), receiver) == too_old;
  sender.timestamp = late - top_byte;
  ok = ok && streams.verify(encode_signed(heartbeat, sender).frame(), receiver) == replayed;
  sender.timestamp = late + top_byte;
  ok = ok && streams.verify(encode_signed(heartbeat, sender).frame(), receiver) == good;
  return ok && receiver.timestamp == late + top_byte;
}
static_assert(signing_uses_all_48_bits());

// A link's clock that has run past the largest time a frame can carry sends timestamps that
// start again from zero, as those of the C library do. What it then accepts must not start
// again with them: to the senders it knows of, time has stopped at the largest.
constexpr bool signing_clock_stops_at_its_limit() {
  using enum mav::SignatureStatus;
  constexpr std::uint64_t limit = (std::uint64_t{1} << 48) - 1;
  mav::SigningLink receiver{test_key(), 0, limit + 1000};
  mav::SigningStreams<2> streams;
  mav::SigningLink early{test_key(), 4, 5};
  mav::SigningLink last{test_key(), 5, limit};
  return streams.verify(encode_signed(heartbeat, early).frame(), receiver) == too_old &&
         streams.verify(encode_signed(heartbeat, last).frame(), receiver) == good &&
         streams.verify(encode_signed(heartbeat, early).frame(), receiver) == too_old;
}
static_assert(signing_clock_stops_at_its_limit());

// A view is given only of bytes that are one frame by their framing: the start byte, flags
// that say how long the header and the end are, and exactly as many bytes as that makes.
constexpr bool only_a_frame_is_viewed() {
  const Encoded good = encode(heartbeat);
  const auto viewed = [](const Encoded& e, std::size_t size) {
    return mav::FrameView::from(std::span<const std::byte>(e.bytes).first(size)).has_value();
  };
  bool ok = viewed(good, good.size) && !viewed(good, good.size - 1) && !viewed(good, good.size + 1);
  ok = ok && !viewed(good, 0) && !viewed(good, 2);
  Encoded other = good;
  other.bytes[0] = std::byte{0x55};  // not a start byte
  ok = ok && !viewed(other, good.size);
  other = good;
  other.bytes[2] = std::byte{0x80};  // a flag this library does not know: the size cannot be told
  ok = ok && !viewed(other, good.size);
  other = good;
  other.bytes[2] = std::byte{mav::iflag_signed};  // signed, so 13 bytes longer than this
  return ok && !viewed(other, good.size) && viewed(other, good.size + mav::signature_size);
}
static_assert(only_a_frame_is_viewed());

// Tables of two dialects become one. A message that both have is kept once; two different
// messages with one ID cannot be told apart on a link, and a program with both does not
// compile, which run.sh tries with TWO_MESSAGES_WITH_ONE_ID.
constexpr std::array<mav::Entry, 2> one_dialect{{{mav::MessageId{7}, 50, 9, 9}, {mav::MessageId{300}, 60, 4, 6}}};
#ifdef TWO_MESSAGES_WITH_ONE_ID
constexpr std::uint8_t other_crc_extra = 61;
#else
constexpr std::uint8_t other_crc_extra = 60;
#endif
constexpr std::array<mav::Entry, 2> other_dialect{
    {{mav::MessageId{2}, 70, 1, 1}, {mav::MessageId{300}, other_crc_extra, 4, 6}}};
constexpr std::span<const mav::Entry> both_dialects = mav::merge_entries({one_dialect, other_dialect});
static_assert(both_dialects.size() == 3 && both_dialects[0].id == mav::MessageId{2} &&
              both_dialects[1].id == mav::MessageId{7} && both_dialects[2].id == mav::MessageId{300});

// A frame written into the payload of another message. If the table does not know the outer
// message, the parser cannot check it, and must still not find the inner frame while it is
// in step with the sender: the bytes of a payload are not the sender's words.
constexpr Encoded tunnel_of(const Encoded& inner, mav::SigningLink* signing = nullptr) {
  Encoded e;
  e.size = mav::encode_raw(mav::MessageId{0xabcdef}, 99, std::span<const std::byte>(inner.bytes).first(inner.size),
                           {42, 1}, 7, e.bytes, signing);
  return e;
}
struct Found {
  std::uint64_t ids = 1;  // the message IDs delivered, packed into one number
  std::uint32_t unknown = 0;
  std::uint32_t skipped = 0;
  constexpr bool operator==(const Found&) const = default;
};
// Feeds `stream` as [0, cut) and [cut, size), then says that the data ended.
constexpr Found frames_in(const Stream& stream, std::size_t cut, mav::ParserOptions options = {}) {
  const std::span<const std::byte> all(stream.bytes.data(), stream.size);
  mav::Parser parser{table, options};
  Found found;
  const auto on_frame = [&](const mav::Received& r) {
    found.ids = found.ids * 1000 + std::to_underlying(r.frame.message_id()) % 1000;
  };
  parser.feed(all.first(cut), on_frame);
  parser.feed(all.subspan(cut), on_frame);
  parser.flush(on_frame);
  found.unknown = parser.stats().unknown_frames;
  found.skipped = parser.stats().skipped_bytes;
  return found;
}
constexpr bool every_cut_gives(const Stream& stream, const Found& expected, mav::ParserOptions options = {}) {
  for (std::size_t cut = 0; cut <= stream.size; ++cut) {
    if (frames_in(stream, cut, options) != expected) {
      return false;
    }
  }
  return true;
}
constexpr Stream stream_of(std::initializer_list<Encoded> frames, std::initializer_list<std::byte> tail = {}) {
  Stream s;
  for (const Encoded& e : frames) {
    s.add_bytes(std::span<const std::byte>(e.bytes).first(e.size));
  }
  s.add_bytes(std::span<const std::byte>(tail.begin(), tail.size()));
  return s;
}
constexpr Encoded smuggled = encode(param_set(), {255, 190});  // message 23
constexpr Encoded tunnel = tunnel_of(smuggled);
constexpr std::uint32_t tunnel_size = static_cast<std::uint32_t>(tunnel.size);
// Between two frames, and as the last thing sent: passed over whole, wherever the stream is cut.
static_assert(every_cut_gives(stream_of({encode(heartbeat), tunnel, encode(heartbeat)}), {1'000'000, 1, tunnel_size}));
static_assert(every_cut_gives(stream_of({encode(heartbeat), tunnel}), {1'000, 1, tunnel_size}));
static_assert(every_cut_gives(stream_of({tunnel, tunnel, encode(heartbeat)}), {1'000, 2, 2 * tunnel_size}));
// Before a MAVLink 1 frame, of which only the start byte is known here.
static_assert(every_cut_gives(stream_of({tunnel}, {std::byte{0xfe}}), {1, 1, tunnel_size + 1}));
// Signed, the same.
constexpr Encoded signed_tunnel() {
  mav::SigningLink link{test_key(), 3, 1000};
  return tunnel_of(smuggled, &link);
}
static_assert(every_cut_gives(stream_of({signed_tunnel(), encode(heartbeat)}),
                              {1'000, 1, static_cast<std::uint32_t>(signed_tunnel().size)}));
// A router that forwards unknown messages gets the outer frame, and nothing from inside it.
static_assert(every_cut_gives(stream_of({tunnel, encode(heartbeat)}), {1'000'000 + 0xabcdef % 1000 * 1000, 1, 0},
                              {.deliver_unknown = true}));
// What looks like an unknown frame but is not followed by a frame is noise, and noise is
// searched: this is how a real frame behind a false start is found.
static_assert(every_cut_gives(stream_of({tunnel}, {std::byte{0}}),
                              {1'023, 0, tunnel_size + 1 - static_cast<std::uint32_t>(smuggled.size)}));

// A frame of a known message that fails its check, with a frame in its payload: one wrong
// bit must not be enough to have the payload searched. Right after a frame it is the next
// frame, damaged, and is passed over whole like an unknown one.
constexpr Encoded damaged_carrier() {
  FILE_TRANSFER_PROTOCOL carrier{};
  for (std::size_t i = 0; i < smuggled.size; ++i) {
    carrier.payload[i] = std::to_integer<std::uint8_t>(smuggled.bytes[i]);
  }
  Encoded e = encode(carrier, {255, 190});
  e.bytes[4] ^= std::byte{1};  // the sequence number
  return e;
}
constexpr std::uint32_t carrier_size = static_cast<std::uint32_t>(damaged_carrier().size);
static_assert(every_cut_gives(stream_of({encode(heartbeat), damaged_carrier(), encode(heartbeat)}),
                              {1'000'000, 0, carrier_size}));
static_assert(every_cut_gives(stream_of({damaged_carrier(), encode(heartbeat)}), {1'000, 0, carrier_size}));
static_assert(every_cut_gives(stream_of({encode(heartbeat), damaged_carrier()}), {1'000, 0, carrier_size}));
// After noise it is taken for more noise and searched, as noise is.
constexpr Encoded one_noise_byte() {
  Encoded e;
  e.size = 1;
  return e;
}
static_assert(every_cut_gives(stream_of({one_noise_byte(), damaged_carrier(), encode(heartbeat)}),
                              {1'023'000, 0, 1 + carrier_size - static_cast<std::uint32_t>(smuggled.size)}));
// Asked to deliver frames with a wrong CRC, the parser delivers it and goes on behind it.
static_assert(every_cut_gives(stream_of({damaged_carrier(), encode(heartbeat)}), {1'110'000, 0, 0},
                              {.deliver_bad_crc = true}));

// The work that noise can cause is bounded. What looks like a frame and fails its check
// after noise is searched, which finds the frame in the carrier's payload. After enough of
// that, such a frame is passed over whole, and after good frames it is searched again.
constexpr bool noise_is_searched_up_to_a_limit() {
  mav::Parser parser{table};
  int found_inside = 0;
  const auto feed = [&](const Encoded& e) {
    parser.feed(std::span<const std::byte>(e.bytes).first(e.size),
                [&](const mav::Received& r) { found_inside += r.frame.message_id() == mav::id_of<PARAM_SET>; });
  };
  Encoded failing = encode(heartbeat);
  failing.bytes[4] ^= std::byte{1};
  feed(one_noise_byte());
  feed(damaged_carrier());
  bool ok = found_inside == 1;
  for (std::size_t checked = 0; checked < 2 * mav::Parser::noise_limit; checked += failing.size) {
    feed(failing);
  }
  feed(damaged_carrier());
  ok = ok && found_inside == 1;
  for (int i = 0; i < 4; ++i) {
    feed(encode(heartbeat));
  }
  feed(one_noise_byte());
  feed(damaged_carrier());
  return ok && found_inside == 2;
}
static_assert(noise_is_searched_up_to_a_limit());

// reset() makes the parser as new: the unfinished frame is forgotten, and what comes next is
// taken for the start of a frame, whatever came before.
constexpr bool reset_starts_anew() {
  mav::Parser parser{table};
  int frames = 0, found_inside = 0;
  const auto on_frame = [&](const mav::Received& r) {
    ++frames;
    found_inside += r.frame.message_id() == mav::id_of<PARAM_SET>;
  };
  const auto feed = [&](const Encoded& e, std::size_t size) {
    parser.feed(std::span<const std::byte>(e.bytes).first(size), on_frame);
  };
  const Encoded beat = encode(heartbeat);
  feed(beat, beat.size / 2);  // the start of a frame, kept
  parser.reset();
  feed(beat, beat.size);
  bool ok = frames == 1 && parser.stats().skipped_bytes == 0;  // the kept half was not given up byte by byte

  feed(one_noise_byte(), 1);
  parser.reset();
  feed(damaged_carrier(), damaged_carrier().size);  // as if right after a frame: not searched
  feed(beat, beat.size);
  ok = ok && frames == 2 && found_inside == 0;

  // Nor is the work wasted on noise remembered.
  Encoded failing = beat;
  failing.bytes[4] ^= std::byte{1};
  feed(one_noise_byte(), 1);
  for (std::size_t checked = 0; checked < 2 * mav::Parser::noise_limit; checked += failing.size) {
    feed(failing, failing.size);
  }
  parser.reset();
  feed(one_noise_byte(), 1);
  feed(damaged_carrier(), damaged_carrier().size);
  return ok && found_inside == 1;
}
static_assert(reset_starts_anew());

// Links with one key that remember their senders together: a frame accepted on one is a
// replay on the other. Each on its own would accept it once more.
constexpr bool receivers_share_senders() {
  using enum mav::SignatureStatus;
  mav::SigningLink sender{test_key(), 3, 1000};
  const Encoded frame = encode_signed(heartbeat, sender);
  const auto status = [&](auto& receiver) {
    mav::SignatureStatus seen{};
    receiver.feed(std::span<const std::byte>(frame.bytes).first(frame.size),
                  [&](const mav::Received& r) { seen = r.signature; });
    return seen;
  };
  mav::SigningLink radio_link{test_key(), 1, 900};
  mav::SigningLink udp_link{test_key(), 2, 900};
  mav::SigningStreams<4> streams;
  mav::Receiver<0> radio{table, &radio_link, {}, streams};
  mav::Receiver<0> udp{table, &udp_link, {}, streams};
  bool ok = status(radio) == good && status(udp) == replayed && status(radio) == replayed && streams.size() == 1;

  mav::SigningLink third_link{test_key(), 4, 900};
  mav::Receiver<2> alone{table, &third_link};
  ok = ok && status(alone) == good && status(alone) == replayed;
  mav::Receiver<0> no_room{table, &third_link};  // nothing shared and no memory of its own
  return ok && status(no_room) == too_many_senders;
}
static_assert(receivers_share_senders());

// Links that share their senders are one clock to them. A sender whose clock is a minute
// ahead moves the clock of the link it is heard on; that link then finds the senders of the
// other link silent and gives one of their places away. The other link must not go by its
// own clock, still behind, and take the forgotten sender's last frame once more.
constexpr bool shared_senders_share_the_time() {
  using enum mav::SignatureStatus;
  constexpr std::uint64_t now = 100'000'000, minute = 6'000'000;
  mav::SigningLink radio{test_key(), 1, now - minute - 1000};
  mav::SigningLink udp{test_key(), 2, now - minute - 1000};
  mav::SigningStreams<3> streams;
  mav::SigningLink long_ago{test_key(), 7, now - minute - 1000};
  mav::SigningLink victim{test_key(), 8, now};
  mav::SigningLink ahead{test_key(), 9, now + minute + 1000};
  mav::SigningLink newcomer{test_key(), 10, now + minute + 1000};
  bool ok = streams.verify(encode_signed(heartbeat, long_ago).frame(), udp) == good;
  radio.timestamp = udp.timestamp = now;  // set from the clock, as the caller does
  const Encoded heard = encode_signed(heartbeat, victim);
  ok = ok && streams.verify(heard.frame(), udp) == good && streams.verify(heard.frame(), udp) == replayed;
  ok = ok && streams.verify(encode_signed(heartbeat, ahead).frame(), radio) == good && streams.size() == 3;
  ok = ok && streams.verify(encode_signed(heartbeat, newcomer).frame(), radio) == good;  // in the victim's place
  return ok && udp.timestamp == now && streams.verify(heard.frame(), udp) == too_old;
}
static_assert(shared_senders_share_the_time());

// A signed frame goes through the parser like any other.
constexpr bool parser_takes_signed_frames() {
  mav::SigningLink sender{test_key(), 3, 1000};
  const Encoded e = encode_signed(wide_target, sender, {70000, 2});
  mav::Parser parser{table};
  std::size_t found = 0;
  parser.feed(std::span<const std::byte>(e.bytes).first(e.size), [&](const mav::Received& r) {
    found += r.frame.is_signed() && r.crc == mav::CrcStatus::good && r.frame.bytes().size() == e.size;
  });
  return e.size == 17 + 18 + 2 + 13 && found == 1;
}
static_assert(parser_takes_signed_frames());

// Parameter values in the float of PARAM_SET.
static_assert(mav::ParamMessage<PARAM_SET> && !mav::ParamMessage<HEARTBEAT>);
static_assert(mav::detail::param_type_number<std::uint8_t> == 1 && mav::detail::param_type_number<std::int8_t> == 2 &&
              mav::detail::param_type_number<std::uint16_t> == 3 && mav::detail::param_type_number<std::int16_t> == 4 &&
              mav::detail::param_type_number<std::uint32_t> == 5 && mav::detail::param_type_number<std::int32_t> == 6 &&
              mav::detail::param_type_number<float> == 9);

template <class T>
constexpr bool param_round_trips(T value, mav::ParamEncoding encoding) {
  PARAM_SET msg{};
  mav::set_param(msg, value, encoding);
  const auto back = mav::get_param(msg, encoding);
  // Through a frame as well: the float must survive the wire whatever bits it holds.
  const auto decoded = mav::decode<PARAM_SET>(encode(msg).frame());
  return back && std::holds_alternative<T>(*back) && std::get<T>(*back) == value && decoded &&
         mav::get_param(*decoded, encoding) == back;
}
constexpr bool params_round_trip(mav::ParamEncoding encoding) {
  return param_round_trips<std::uint8_t>(200, encoding) && param_round_trips<std::int8_t>(-100, encoding) &&
         param_round_trips<std::uint16_t>(60000, encoding) && param_round_trips<std::int16_t>(-30000, encoding) &&
         param_round_trips<std::uint32_t>(16000000, encoding) && param_round_trips<std::int32_t>(-16000000, encoding) &&
         param_round_trips<float>(-2.5f, encoding) && param_round_trips<std::int32_t>(0, encoding);
}
static_assert(params_round_trip(mav::ParamEncoding::bytewise) && params_round_trip(mav::ParamEncoding::c_cast));
// Bytewise keeps every bit; a cast does not beyond 24 bits.
static_assert(param_round_trips<std::int32_t>(-2147483647, mav::ParamEncoding::bytewise) &&
              param_round_trips<std::uint32_t>(0xfffffffe, mav::ParamEncoding::bytewise));
static_assert(mav::param_to_float<std::int32_t>(5, mav::ParamEncoding::c_cast) == 5.0f);
static_assert(std::bit_cast<std::uint32_t>(mav::param_to_float<std::int8_t>(-1, mav::ParamEncoding::bytewise)) == 0xff);
// A cast from a float out of range gives the nearest value, not-a-number gives zero.
static_assert(mav::param_from_float<std::uint8_t>(300.0f, mav::ParamEncoding::c_cast) == 255 &&
              mav::param_from_float<std::int8_t>(-300.0f, mav::ParamEncoding::c_cast) == -128 &&
              mav::param_from_float<std::int32_t>(3e9f, mav::ParamEncoding::c_cast) == 2147483647 &&
              mav::param_from_float<std::int16_t>(std::numeric_limits<float>::quiet_NaN(),
                                                  mav::ParamEncoding::c_cast) == 0);

constexpr bool param_variant_works() {
  PARAM_SET msg{};
  mav::set_param(msg, mav::ParamValue{std::int16_t{-7}}, mav::ParamEncoding::bytewise);
  bool ok = msg.param_type == MAV_PARAM_TYPE::INT16 &&
            mav::get_param(msg, mav::ParamEncoding::bytewise) == mav::ParamValue{std::int16_t{-7}};
  msg.param_type = MAV_PARAM_TYPE::INT64;  // does not fit a float
  return ok && !mav::get_param(msg, mav::ParamEncoding::bytewise);
}
static_assert(param_variant_works());

// Questions by name.
static_assert(mav::has_message<^^mavlink::common, "TIMESYNC"> && !mav::has_message<^^mavlink::common, "NO_SUCH">);
static_assert(!mav::has_message<^^mavlink::common, "MAV_TYPE"> && mav::has_enum<^^mavlink::common, "MAV_TYPE">);
static_assert(mav::has_field<TIMESYNC, "target_system"> && !mav::has_field<TIMESYNC, "no_such">);
static_assert(mav::has_enumerator<MAV_TYPE, "QUADROTOR"> && !mav::has_enumerator<MAV_TYPE, "SPACESHIP">);
static_assert(mav::enumerator_or<MAV_TYPE, "QUADROTOR">(MAV_TYPE::GENERIC) == MAV_TYPE::QUADROTOR);
static_assert(mav::enumerator_or<MAV_TYPE, "SPACESHIP">(MAV_TYPE::GENERIC) == MAV_TYPE::GENERIC);

// This compiles although HEARTBEAT has no target_system: that is the point.
constexpr bool sets_by_name() {
  TIMESYNC timesync{};
  HEARTBEAT beat{.custom_mode = 4};
  bool ok = mav::set<"target_system">(timesync, 70000) && timesync.target_system == 70000;
  ok = ok && !mav::set<"target_system">(beat, 70000);
  ok = ok && mav::get_or<"target_system">(timesync, 1u) == 70000 && mav::get_or<"target_system">(beat, 1u) == 1;
  return ok && mav::get_or<"custom_mode">(beat, 0u) == 4;
}
static_assert(sets_by_name());

// Addresses of messages, by annotation.
static_assert(mav::Targeted<TIMESYNC> && mav::ComponentTargeted<TIMESYNC> && mav::Targeted<PARAM_SET>);
static_assert(!mav::Targeted<HEARTBEAT> && !mav::Targeted<STATUSTEXT>);
static_assert(mav::target(wide_target) == mav::Address{100000, 9});

constexpr bool sets_target() {
  TIMESYNC m{.tc1 = 5};
  mav::set_target(m, {70000, 3});
  return m.target_system == 70000 && m.target_component == 3 && m.tc1 == 5 && mav::target(m) == mav::Address{70000, 3};
}
static_assert(sets_target());

// encode_to() gives the same bytes as setting the target and encoding, and leaves the
// message alone. Narrow and wide targets.
constexpr bool encode_to_matches(mav::Address to) {
  const TIMESYNC original{.tc1 = 5, .ts1 = -6, .target_system = 42, .target_component = 43};
  TIMESYNC readdressed = original;
  mav::set_target(readdressed, to);
  Encoded direct;
  direct.size = mav::encode_to(to, original, {1, 1}, 7, direct.bytes);
  const Encoded expected = encode(readdressed);
  return direct.size == expected.size && direct.bytes == expected.bytes && original.target_system == 42;
}
static_assert(encode_to_matches({9, 2}) && encode_to_matches({70000, 2}) && encode_to_matches({0, 0}));

// The sending side of a link: sequence numbers, our address, replies to a received frame.
constexpr bool sender_sends() {
  mav::Sender link{{70000, 5}};
  std::array<std::byte, mav::max_frame_size> out{};
  std::size_t size = link.encode(heartbeat, out);
  auto frame = *mav::FrameView::from(std::span<const std::byte>(out).first(size));
  bool ok = frame.sequence() == 0 && mav::source_of(frame) == mav::Address{70000, 5} && link.next_sequence() == 1;

  // A buffer too small sends nothing and does not use up a sequence number.
  ok = ok && link.encode(heartbeat, std::span<std::byte>(out).first(5)) == 0 && link.next_sequence() == 1;

  // A reply goes to whoever sent the request.
  const Encoded request_bytes = encode(TIMESYNC{.tc1 = 1}, {300, 7});
  const mav::Received request{request_bytes.frame(), table.find(mav::id_of<TIMESYNC>), mav::CrcStatus::good};
  ok = ok && request.source() == mav::Address{300, 7} && request.target() == mav::Address{0, 0};
  size = link.encode_to(request.source(), TIMESYNC{.tc1 = 2, .ts1 = 1}, out);
  frame = *mav::FrameView::from(std::span<const std::byte>(out).first(size));
  const mav::Received reply{frame, table.find(mav::id_of<TIMESYNC>), mav::CrcStatus::good};
  ok = ok && frame.sequence() == 1 && reply.target() == mav::Address{300, 7} && link.next_sequence() == 2;
  ok = ok && mav::crc_ok(frame, mav::message_info<TIMESYNC>.crc_extra);

  // The sequence number wraps.
  for (int i = 0; i < 254; ++i) {
    link.encode(heartbeat, out);
  }
  ok = ok && link.next_sequence() == 0;

  // With signing state, frames are signed.
  mav::SigningLink signing{test_key(), 3, 1000};
  mav::Sender signer{{1, 1}, &signing};
  size = signer.encode(heartbeat, out);
  return ok && mav::FrameView::from(std::span<const std::byte>(out).first(size))->is_signed() &&
         signing.timestamp == 1001;
}
static_assert(sender_sends());

// Router: addresses read from frames.
static_assert(mav::source_of(encode(heartbeat, {70000, 2}).frame()) == mav::Address{70000, 2});
static_assert(mav::target_of(encode(heartbeat).frame(), table.find(mav::id_of<HEARTBEAT>)) == mav::Address{0, 0});
static_assert(mav::target_of(encode(param_set()).frame(), table.find(mav::id_of<PARAM_SET>)) == mav::Address{255, 1});
static_assert(mav::target_of(encode(wide_target).frame(), table.find(mav::id_of<TIMESYNC>)) == mav::Address{100000, 9});
// An unknown message: the header target is still seen, a payload target is not.
static_assert(mav::target_of(encode(wide_target).frame(), nullptr) == mav::Address{100000, 0});
static_assert(mav::target_of(encode(param_set()).frame(), nullptr) == mav::Address{0, 0});
// Target fields that were trimmed away read as zero.
static_assert(mav::target_of(encode(TIMESYNC{.tc1 = 1}).frame(), table.find(mav::id_of<TIMESYNC>)) ==
              mav::Address{0, 0});

constexpr bool router_routes() {
  constexpr mav::LinkMask a = 1, b = 2, c = 4;
  mav::Router<16> router{a | b | c};
  bool ok = router.route(mav::Address{0, 0}, 0) == (b | c);  // broadcast: all but the source
  ok = ok && router.route(mav::Address{7, 1}, 0) == 0;       // never heard: nowhere

  ok = ok && router.learn({7, 1}, 1) && router.learn({7, 2}, 2) && router.learn({70000, 1}, 2);
  ok = ok && router.route(mav::Address{7, 1}, 0) == b;  // the component
  ok = ok && router.route(mav::Address{7, 2}, 0) == c;
  ok = ok && router.route(mav::Address{7, 0}, 0) == (b | c);  // the whole system
  ok = ok && router.route(mav::Address{7, 9}, 0) == (b | c);  // unknown component: its system
  ok = ok && router.route(mav::Address{70000, 1}, 0) == c;
  ok = ok && router.route(mav::Address{7, 1}, 1) == 0;  // not back where it came from
  ok = ok && router.route(mav::Address{7, 0}, 1) == c;

  // A whole frame: the sender is learned, the target looked up.
  ok = ok &&
       router.route(encode(param_set(), {9, 9}).frame(), table.find(mav::id_of<PARAM_SET>), 0) == 0;  // to 255: unknown
  ok = ok && router.route(mav::Address{9, 9}, 1) == a;
  router.set_links(a | b);
  ok = ok && router.route(mav::Address{0, 0}, 0) == b && router.route(mav::Address{7, 0}, 0) == b;  // link c is gone

  // Link numbers end at 31: a higher one learns nothing and excludes nothing.
  ok = ok && !router.learn({8, 1}, 32) && router.route(mav::Address{8, 1}, 0) == 0;
  ok = ok && router.route(mav::Address{0, 0}, 40) == (a | b) && router.refused() == 0;
  return ok;
}
static_assert(router_routes());

constexpr bool router_forgets() {
  mav::Router<16> router{7};
  router.learn({7, 1}, 1);
  router.tick();
  bool ok = router.route(mav::Address{7, 1}, 0) == 2;  // one tick: still known
  router.learn({7, 1}, 2);                             // it moved to link 2
  ok = ok && router.route(mav::Address{7, 1}, 0) == (2 | 4);
  router.tick();
  ok = ok && router.route(mav::Address{7, 1}, 0) == 4;  // link 1 dropped
  router.tick();
  router.tick();
  return ok && router.route(mav::Address{7, 1}, 0) == 0 && router.size() == 0;
}
static_assert(router_forgets());

// Many senders, more than fit: those that fit stay reachable through additions and removals.
constexpr bool router_table_holds() {
  mav::Router<64> router{3};
  std::size_t learned = 0;
  for (std::uint32_t system = 1; system <= 40; ++system) {
    learned += router.learn({system * 1000, 1}, 1);  // two records each: the table fills up
  }
  bool ok = learned > 20 && learned < 40 && router.size() <= 63 && router.refused() == 40 - learned;
  // Whoever is in the table stays reachable and can be heard again while it is full.
  ok = ok && router.learn({1000, 1}, 0) && router.route(mav::Address{1000, 1}, 2) == 3;
  router.tick();
  for (std::uint32_t system = 1; system <= learned; ++system) {
    router.learn({system * 1000, 1}, 1);
  }
  router.tick();
  for (std::uint32_t system = 1; system <= learned; ++system) {
    ok = ok && router.route(mav::Address{system * 1000, 1}, 0) == 2;
  }
  // Keep every third alive across two ticks; the others must go, the kept ones stay findable.
  for (int round = 0; round < 2; ++round) {
    router.tick();
    for (std::uint32_t system = 3; system <= learned; system += 3) {
      router.learn({system * 1000, 1}, 1);
    }
  }
  for (std::uint32_t system = 1; system <= learned; ++system) {
    ok = ok && router.route(mav::Address{system * 1000, 1}, 0) == (system % 3 == 0 ? 2u : 0u);
  }
  return ok && router.size() == 2 * (learned / 3);
}
static_assert(router_table_holds());

// A router like that of mavros: links have a kind (FCU, GCS, UAS), a frame never goes to a
// link of the kind it came from, and one link has many peers behind it. The kinds are a mask
// the caller applies to the answer.
constexpr PARAM_SET param_set_to(mav::Address to) {
  PARAM_SET msg{.target_system = static_cast<std::uint8_t>(to.system), .target_component = to.component};
  msg.param_id.set("P");
  return msg;
}
constexpr bool routes_like_mavros() {
  enum : unsigned { fcu, gcs_udp, gcs_radio, uas };
  constexpr mav::LinkMask fcus = 1u << fcu;
  constexpr mav::LinkMask gcss = 1u << gcs_udp | 1u << gcs_radio;
  constexpr mav::LinkMask uass = 1u << uas;
  constexpr std::array<mav::LinkMask, 4> same_kind{fcus, gcss, gcss, uass};
  mav::Router<64> router{fcus | gcss | uass};
  const auto route = [&](const Encoded& e, unsigned from) {
    return router.route(e.frame(), table.find(e.frame().message_id()), from) & ~same_kind[from];
  };
  constexpr mav::Address autopilot{1, 1}, camera{1, 100}, second_vehicle{2, 1};  // all behind the FCU link
  constexpr mav::Address qgc{255, 190}, tablet{254, 190};                        // both on the UDP link
  constexpr mav::Address radio_gcs{253, 1};
  constexpr mav::Address node{1, 191};  // a program on the companion computer: the system of the autopilot

  // Heartbeats are broadcasts: to every link of another kind. Each one teaches where its sender is.
  bool ok = route(encode(heartbeat, autopilot), fcu) == (gcss | uass);
  ok = ok && route(encode(heartbeat, camera), fcu) == (gcss | uass);
  ok = ok && route(encode(heartbeat, second_vehicle), fcu) == (gcss | uass);
  ok = ok && route(encode(heartbeat, qgc), gcs_udp) == (fcus | uass);  // not to the radio: a GCS link too
  ok = ok && route(encode(heartbeat, tablet), gcs_udp) == (fcus | uass);
  ok = ok && route(encode(heartbeat, radio_gcs), gcs_radio) == (fcus | uass);
  ok = ok && route(encode(heartbeat, node), uas) == (fcus | gcss);

  // To one peer of several on a link: that link, whoever else is there.
  ok = ok && route(encode(param_set_to(autopilot), qgc), gcs_udp) == fcus;
  ok = ok && route(encode(param_set_to(camera), qgc), gcs_udp) == fcus;
  ok = ok && route(encode(param_set_to(second_vehicle), radio_gcs), gcs_radio) == fcus;
  ok = ok && route(encode(param_set_to(tablet), autopilot), fcu) == 1u << gcs_udp;
  ok = ok && route(encode(param_set_to(radio_gcs), second_vehicle), fcu) == 1u << gcs_radio;
  // One system on two links: a component is found where it is, the whole system on both.
  ok = ok && route(encode(param_set_to(node), qgc), gcs_udp) == uass;
  ok = ok && route(encode(param_set_to({1, 0}), qgc), gcs_udp) == (fcus | uass);
  ok = ok && route(encode(param_set_to(autopilot), node), uas) == fcus;
  // Between peers of one link, and between links of one kind: nowhere.
  ok = ok && route(encode(param_set_to(autopilot), second_vehicle), fcu) == 0;
  ok = ok && route(encode(param_set_to(tablet), qgc), gcs_udp) == 0;
  ok = ok && route(encode(param_set_to(qgc), radio_gcs), gcs_radio) == 0;
  // To somebody never heard: nowhere.
  ok = ok && route(encode(param_set_to({42, 1}), qgc), gcs_udp) == 0;

  // The tablet leaves: two ticks later it is forgotten, the others on its link are not.
  for (int round = 0; round < 2; ++round) {
    router.tick();
    for (const mav::Address peer : {autopilot, camera, second_vehicle}) {
      router.learn(peer, fcu);
    }
    router.learn(qgc, gcs_udp);
  }
  ok = ok && route(encode(param_set_to(tablet), autopilot), fcu) == 0;
  return ok && route(encode(param_set_to(qgc), autopilot), fcu) == 1u << gcs_udp;
}
static_assert(routes_like_mavros());

// Text, for logs. Each form is compared with the exact text expected; float fields can be
// written only at run time and are covered by the test against pymavlink.
template <std::size_t N = 512>
struct Text {
  std::array<char, N> chars{};
  std::size_t size = 0;

  constexpr std::string_view view() const { return {chars.data(), size}; }
};

template <class M, std::size_t N = 512>
constexpr Text<N> json_of(const M& msg, mav::TextOptions options = {}) {
  Text<N> text;
  text.size = mav::to_json(msg, text.chars, options);
  return text;
}

template <class M>
constexpr Text<> yaml_of(const M& msg, mav::TextOptions options = {}) {
  Text<> text;
  text.size = mav::to_yaml(msg, text.chars, options);
  return text;
}

constexpr HEARTBEAT text_heartbeat() {
  HEARTBEAT beat{};
  beat.type = MAV_TYPE::QUADROTOR;
  beat.autopilot = MAV_AUTOPILOT::FLIX;
  beat.base_mode = MAV_MODE_FLAG{0x81};
  beat.custom_mode = 4000000000;
  beat.system_status = MAV_STATE{77};  // no entry has this value
  return beat;
}

static_assert(
    json_of(text_heartbeat()).view() ==
    R"({"HEARTBEAT":{"type":"QUADROTOR","autopilot":"FLIX","base_mode":["CUSTOM_MODE_ENABLED","SAFETY_ARMED"],)"
    R"("custom_mode":4000000000,"system_status":77,"mavlink_version":3}})");
static_assert(json_of(text_heartbeat(), {.enum_names = false}).view() ==
              R"({"HEARTBEAT":{"type":2,"autopilot":21,"base_mode":129,"custom_mode":4000000000,)"
              R"("system_status":77,"mavlink_version":3}})");
static_assert(yaml_of(text_heartbeat()).view() ==
              "- HEARTBEAT:\n"
              "    type: QUADROTOR\n"
              "    autopilot: FLIX\n"
              "    base_mode: [CUSTOM_MODE_ENABLED, SAFETY_ARMED]\n"
              "    custom_mode: 4000000000\n"
              "    system_status: 77\n"
              "    mavlink_version: 3\n");

// A buffer that is too small gets nothing; one of the exact size is enough.
static_assert(json_of<HEARTBEAT, 20>(text_heartbeat()).size == 0);
constexpr std::size_t exact = json_of(text_heartbeat()).size;
static_assert(json_of<HEARTBEAT, exact>(text_heartbeat()).size == exact &&
              json_of<HEARTBEAT, exact - 1>(text_heartbeat()).size == 0);

// Through a function instead of a buffer: the same text, piece by piece.
constexpr bool sink_gets_the_same_text() {
  Text<> text;
  mav::to_json(text_heartbeat(), [&](std::string_view piece) {
    for (const char c : piece) {
      text.chars[text.size++] = c;
    }
  });
  return text.view() == json_of(text_heartbeat()).view();
}
static_assert(sink_gets_the_same_text());

// Flags: bits without a name follow the names as one number; no bits set is an empty list.
constexpr HEARTBEAT heartbeat_with_mode(std::uint8_t mode) {
  HEARTBEAT beat{};
  beat.base_mode = MAV_MODE_FLAG{mode};
  return beat;
}
static_assert(json_of(heartbeat_with_mode(0)).view().contains(R"("base_mode":[],)"));
constexpr AUTOPILOT_VERSION version_with_capabilities(std::uint64_t capabilities) {
  AUTOPILOT_VERSION version{};
  version.capabilities = MAV_PROTOCOL_CAPABILITY{capabilities};  // its highest bits have no name
  return version;
}
static_assert(json_of<AUTOPILOT_VERSION, 1024>(version_with_capabilities(0xa000'0000'0000'0003))
                  .view()
                  .contains(R"("capabilities":["MISSION_FLOAT","PARAM_FLOAT",11529215046068469760],)"));
static_assert(json_of<AUTOPILOT_VERSION, 1024>(version_with_capabilities(0x8000'0000'0000'0000))
                  .view()
                  .contains(R"("capabilities":[9223372036854775808],)"));
static_assert(mav::enumerator_name(MAV_TYPE::QUADROTOR) == "QUADROTOR" && mav::enumerator_name(MAV_TYPE{250}).empty());
static_assert(mav::message_name<ATTITUDE_QUATERNION> == "ATTITUDE_QUATERNION");

// Strings: quotes, backslashes and control characters are escaped; valid UTF-8 passes; a byte
// that is not valid UTF-8 is escaped, so the output is valid text whatever the field holds.
constexpr STATUSTEXT text_status(std::string_view text) {
  STATUSTEXT msg{};
  msg.severity = MAV_SEVERITY::WARNING;
  msg.text.set(text);
  return msg;
}
static_assert(
    json_of(text_status("say \"hi\"\t\\ \xd0\x96 \xff \xd0")).view() ==
    "{\"STATUSTEXT\":{\"severity\":\"WARNING\",\"text\":\"say \\\"hi\\\"\\u0009\\\\ \xd0\x96 \\u00ff \\u00d0\","
    "\"id\":0,\"chunk_seq\":0}}");
// Valid UTF-8 that a YAML reader refuses or changes is escaped as well: the C1 control
// characters (U+0085 reads back as a space) and the two non-characters U+FFFE and U+FFFF.
// Their neighbours pass.
static_assert(
    json_of(text_status("\xc2\x80 \xc2\x85 \xc2\x9f \xc2\xa0 \xef\xbf\xbd \xef\xbf\xbe \xef\xbf\xbf")).view() ==
    "{\"STATUSTEXT\":{\"severity\":\"WARNING\",\"text\":\"\\u0080 \\u0085 \\u009f \xc2\xa0 \xef\xbf\xbd \\ufffe "
    "\\uffff\","
    "\"id\":0,\"chunk_seq\":0}}");
static_assert(yaml_of(text_status("\xc2\x85\xef\xbf\xbf")).view() ==
              "- STATUSTEXT:\n"
              "    severity: WARNING\n"
              "    text: \"\\u0085\\uffff\"\n"
              "    id: 0\n"
              "    chunk_seq: 0\n");
static_assert(yaml_of(text_status("yes")).view() ==
              "- STATUSTEXT:\n"
              "    severity: WARNING\n"
              "    text: \"yes\"\n"
              "    id: 0\n"
              "    chunk_seq: 0\n");
static_assert(mav::detail::utf8_length("a") == 1 && mav::detail::utf8_length("\xd0\x96") == 2 &&
              mav::detail::utf8_length("\xe2\x82\xac") == 3 && mav::detail::utf8_length("\xf0\x9f\x9a\x81") == 4);
static_assert(mav::detail::utf8_length("\x80") == 0 && mav::detail::utf8_length("\xc0\xaf") == 0 &&
              mav::detail::utf8_length("\xe0\x80\xaf") == 0 && mav::detail::utf8_length("\xed\xa0\x80") == 0 &&
              mav::detail::utf8_length("\xf4\x90\x80\x80") == 0 && mav::detail::utf8_length("\xe2\x82") == 0);

// YAML 1.1 reads some bare words as true, false or null; a name that is one of them is quoted.
static_assert(mav::detail::yaml_plain("yaw") && mav::detail::yaml_plain("SAFETY_ARMED") &&
              mav::detail::yaml_plain("x"));
static_assert(!mav::detail::yaml_plain("y") && !mav::detail::yaml_plain("NO") && !mav::detail::yaml_plain("On") &&
              !mav::detail::yaml_plain("null") && !mav::detail::yaml_plain("FALSE") && !mav::detail::yaml_plain("3D"));

// A frame whose type is known only at run time: found among all messages of the dialect,
// those of included dialects too, and handed over decoded.
constexpr bool visit_finds(mav::FrameView frame, std::string_view expected_start) {
  Text<> text;
  const bool known =
      mav::visit<^^mavlink::common>(frame, [&](const auto& msg) { text.size = mav::to_json(msg, text.chars); });
  return known && text.view().starts_with(expected_start);
}
static_assert(visit_finds(encode(text_heartbeat()).frame(), R"({"HEARTBEAT":{"type":"QUADROTOR")"));
static_assert(visit_finds(encode(text_status("hi")).frame(), R"({"STATUSTEXT":{"severity":"WARNING","text":"hi")"));
static_assert(mav::all_messages<^^mavlink::common>.size() == mavlink::common::entries().size());

constexpr bool visit_refuses_an_unknown_message() {
  Encoded e = encode(text_heartbeat());
  e.bytes[7] = std::byte{3};  // message ID 3: not in the dialect
  bool called = false;
  return !mav::visit<^^mavlink::common>(e.frame(), [&](const auto&) { called = true; }) && !called;
}
static_assert(visit_refuses_an_unknown_message());

// A plain function is a sink as well as a lambda.
constexpr void drop_text(std::string_view) {}
constexpr bool plain_function_is_a_sink() {
  mav::to_json(text_heartbeat(), drop_text);
  mav::to_yaml(text_heartbeat(), drop_text);
  mav::to_json(text_heartbeat(), &drop_text);
  return true;
}
static_assert(plain_function_is_a_sink());

// Keys and passwords are marked by the generator and stay out of the text unless asked for.
static_assert(mav::detail::has_annotation<mav::secret_t>(^^SETUP_SIGNING::secret_key) &&
              mav::detail::has_annotation<mav::secret_t>(^^AUTH_KEY::key) &&
              mav::detail::has_annotation<mav::secret_t>(^^CHANGE_OPERATOR_CONTROL::passkey) &&
              mav::detail::has_annotation<mav::secret_t>(^^WIFI_CONFIG_AP::password) &&
              mav::detail::has_annotation<mav::secret_t>(^^CELLULAR_CONFIG::pin) &&
              mav::detail::has_annotation<mav::secret_t>(^^CELLULAR_CONFIG::new_pin) &&
              mav::detail::has_annotation<mav::secret_t>(^^CELLULAR_CONFIG::puk) &&
              !mav::detail::has_annotation<mav::secret_t>(^^CELLULAR_CONFIG::enable_pin) &&
              !mav::detail::has_annotation<mav::secret_t>(^^SETUP_SIGNING::initial_timestamp) &&
              !mav::detail::has_annotation<mav::secret_t>(^^WIFI_CONFIG_AP::ssid));
constexpr SETUP_SIGNING setup_signing() {
  SETUP_SIGNING msg{.target_system = 1, .target_component = 2, .initial_timestamp = 5};
  msg.secret_key[0] = 171;
  msg.secret_key[31] = 205;
  return msg;
}
static_assert(json_of(setup_signing()).view() ==
              R"({"SETUP_SIGNING":{"target_system":1,"target_component":2,"secret_key":"<secret>",)"
              R"("initial_timestamp":5}})");
static_assert(yaml_of(setup_signing()).view() ==
              "- SETUP_SIGNING:\n"
              "    target_system: 1\n"
              "    target_component: 2\n"
              "    secret_key: \"<secret>\"\n"
              "    initial_timestamp: 5\n");
static_assert(json_of(setup_signing(), {.secrets = true}).view().contains(R"("secret_key":[171,0,0,)") &&
              json_of(setup_signing(), {.secrets = true}).view().contains(R"(,0,205],"initial_timestamp":5)") &&
              yaml_of(setup_signing(), {.secrets = true}).view().contains("    secret_key: [171, 0, 0, "));
constexpr bool passwords_are_hidden() {
  WIFI_CONFIG_AP msg{};
  msg.ssid.set("net");
  msg.password.set("hunter2");
  return json_of(msg).view().contains(R"("ssid":"net","password":"<secret>")") &&
         !json_of(msg).view().contains("hunter2") && !yaml_of(msg).view().contains("hunter2") &&
         json_of(msg, {.secrets = true}).view().contains(R"("password":"hunter2")");
}
static_assert(passwords_are_hidden());

// Raw frames. From payload bytes, the same frame as from the struct.
template <class M>
constexpr Encoded encode_from_payload(const M& msg, mav::Address from = {1, 1}, mav::SigningLink* signing = nullptr) {
  std::array<std::byte, mav::max_payload_size> payload{};
  mav::encode_payload(msg, payload.data());
  Encoded e;
  e.size = mav::encode_raw(mav::entry_of<M>, std::span<const std::byte>(payload).first(mav::message_info<M>.max_len),
                           from, 7, e.bytes, signing);
  return e;
}
static_assert(encode_from_payload(heartbeat).bytes == encode(heartbeat).bytes);
static_assert(encode_from_payload(status_text(), {70000, 2}).bytes == encode(status_text(), {70000, 2}).bytes);
static_assert(encode_from_payload(param_set()).size == encode(param_set()).size);

constexpr bool raw_frames_are_signed_alike() {
  mav::SigningLink first{test_key(), 3, 1000};
  mav::SigningLink second = first;
  return encode_from_payload(heartbeat, {1, 1}, &first).bytes == encode_signed(heartbeat, second).bytes;
}
static_assert(raw_frames_are_signed_alike());

// Addressed while encoding: the target goes into the payload, or into the header if it is wide,
// also when the payload given was cut before the target bytes.
constexpr bool raw_frames_are_addressed() {
  std::array<std::byte, 18> payload{};
  mav::encode_payload(TIMESYNC{.tc1 = 1, .ts1 = 2}, payload.data());
  Encoded whole;
  Encoded cut;
  whole.size = mav::encode_raw_to({100000, 9}, mav::entry_of<TIMESYNC>, payload, {1, 1}, 7, whole.bytes);
  cut.size = mav::encode_raw_to({100000, 9}, mav::entry_of<TIMESYNC>, std::span<const std::byte>(payload).first(9),
                                {1, 1}, 7, cut.bytes);
  return whole.bytes == encode(wide_target).bytes && cut.bytes == whole.bytes && cut.size == whole.size &&
         mav::encode_raw_to({1, 1}, mav::entry_of<HEARTBEAT>, payload, {1, 1}, 7, whole.bytes) == 0;
}
static_assert(raw_frames_are_addressed());

// A payload longer than the message is known to be is sent as it is; an empty one as one zero.
constexpr bool raw_payload_is_kept() {
  constexpr std::array<std::byte, 12> longer{std::byte{1}, std::byte{2}, {}, {}, {}, {},
                                             {},           {},           {}, {}, {}, std::byte{9}};
  Encoded e;
  e.size = mav::encode_raw(mav::entry_of<HEARTBEAT>, longer, {1, 1}, 7, e.bytes);
  bool ok = e.frame().payload_size() == 12 && e.frame().payload()[11] == std::byte{9} &&
            mav::crc_ok(e.frame(), mav::entry_of<HEARTBEAT>.crc_extra);
  e.size = mav::encode_raw(mav::MessageId{3}, 77, {}, {1, 1}, 7, e.bytes);
  ok = ok && e.frame().payload_size() == 1 && mav::crc_ok(e.frame(), 77);
  std::array<std::byte, 300> too_long{};
  ok = ok && mav::encode_raw(mav::entry_of<HEARTBEAT>, too_long, {1, 1}, 7, e.bytes) == 0;
  // 255 bytes are the most a frame carries, however much room there is for it.
  std::array<std::byte, 400> room{};
  std::array<std::byte, 256> filled{};
  filled.fill(std::byte{1});
  const std::span<const std::byte> most = std::span(filled).first(255);
  const std::size_t size = mav::encode_raw(mav::MessageId{3}, 77, most, {1, 1}, 7, room);
  return ok && size == 10 + 255 + 2 && mav::FrameView::from(std::span<const std::byte>(room).first(size)).has_value() &&
         mav::encode_raw(mav::MessageId{3}, 77, filled, {1, 1}, 7, room) == 0;
}
static_assert(raw_payload_is_kept());

// A frame taken apart and put together is the same frame, signature and all.
constexpr bool joins_to_the_same(const Encoded& e) {
  Encoded again;
  again.size = mav::join_frame(mav::split_frame(e.frame()), again.bytes);
  return again.size == e.size && again.bytes == e.bytes;
}
constexpr bool split_frames_join() {
  mav::SigningLink link{test_key(), 3, 1000};
  return joins_to_the_same(encode(heartbeat)) && joins_to_the_same(encode(wide_target, {70000, 2})) &&
         joins_to_the_same(encode_signed(status_text(), link));
}
static_assert(split_frames_join());

constexpr bool bad_parts_do_not_join() {
  const Encoded e = encode(heartbeat);
  std::array<std::byte, mav::max_frame_size> out{};
  mav::FrameParts parts = mav::split_frame(e.frame());
  bool ok = mav::join_frame(parts, std::span(out).first(e.size - 1)) == 0;  // no room
  parts.system = 300;                                                       // does not fit one byte
  ok = ok && mav::join_frame(parts, out) == 0;
  parts.incompat_flags = mav::iflag_sysid32;
  ok = ok && mav::join_frame(parts, out) == e.size + 3;
  parts.incompat_flags = mav::iflag_signed;  // and no signature given
  ok = ok && mav::join_frame(parts, out) == 0;
  parts.incompat_flags = 0x10;  // a flag nobody knows
  return ok && mav::join_frame(parts, out) == 0;
}
static_assert(bad_parts_do_not_join());

// Sequence numbers: gaps are losses, a number at or behind the last one is out of order,
// every sender has its own count, and the numbers wrap at 256.
constexpr bool sequence_numbers_are_followed() {
  mav::SequenceTracker<2> tracker;
  const mav::Address a{1, 1};
  const mav::Address b{70000, 2};
  bool ok = tracker.note(a, 250) == 0 && tracker.note(a, 251) == 0;  // the first frame is no loss
  ok = ok && tracker.note(b, 7) == 0 && tracker.note(a, 254) == 2;   // 252 and 253 are missing
  ok = ok && tracker.note(a, 1) == 2;                                // 255 and 0, across the wrap
  ok = ok && tracker.note(a, 1) == 0 && tracker.note(a, 0) == 0;     // twice, and late
  ok = ok && tracker.note(b, 8) == 0 && tracker.note(a, 2) == 0;
  ok = ok && tracker.note({9, 9}, 100) == 0 && tracker.note({9, 9}, 200) == 0;  // no room: only counted
  const mav::SequenceStats total = tracker.total();
  ok = ok && total.received == 11 && total.lost == 4 && total.out_of_order == 2 && tracker.senders().size() == 2;
  ok = ok && tracker.senders()[0].stats.received == 7 && tracker.senders()[0].stats.lost == 4 &&
       tracker.senders()[1].source == b && tracker.senders()[1].stats.received == 2 && tracker.senders()[1].last == 8;
  // Straight from a frame: this one has sequence 7, which is behind the 8 of its sender.
  ok = ok && tracker.note(encode(heartbeat, b).frame()) == 0 && tracker.total().out_of_order == 3;

  // Half of the numbers are ahead of the last one and half are behind it: 128 ahead is the
  // farthest, with 127 frames lost between; one more is 127 behind.
  mav::SequenceTracker<1> edge;
  edge.note(a, 10);
  ok = ok && edge.note(a, 139) == 0 && edge.total().out_of_order == 1 && edge.senders()[0].last == 10;
  return ok && edge.note(a, 138) == 127 && edge.total().lost == 127 && edge.total().out_of_order == 1;
}
static_assert(sequence_numbers_are_followed());

// The parser counts complete frames of a known message that fail the CRC, delivered or not.
constexpr bool crc_errors_are_counted(bool deliver) {
  Stream s;
  s.add(heartbeat);
  s.add(status_text());
  s.bytes[12] ^= std::byte{1};  // in the payload of the first frame
  s.add(heartbeat);
  mav::Parser parser{table, {.deliver_bad_crc = deliver}};
  std::size_t bad = 0;
  parser.feed(std::span<const std::byte>(s.bytes).first(s.size),
              [&](const mav::Received& r) { bad += r.crc == mav::CrcStatus::bad; });
  return parser.stats().crc_errors == 1 && parser.stats().frames == (deliver ? 3u : 2u) && bad == (deliver ? 1u : 0u);
}
static_assert(crc_errors_are_counted(false) && crc_errors_are_counted(true));

// MAVLink 1. The bytes are those pymavlink and the C library produce for the same values.
template <class M>
constexpr Encoded encode_v1(const M& msg, mav::Address from = {1, 1}) {
  Encoded e;
  e.size = mav::encode_v1(msg, from, 7, e.bytes);
  return e;
}
template <class M, std::size_t N>
constexpr bool encodes_v1_to(const M& msg, const std::array<unsigned char, N>& expected) {
  const Encoded e = encode_v1(msg);
  return e.size == N && std::ranges::equal(std::span<const std::byte>(e.bytes).first(N), expected, {}, {},
                                           [](unsigned char c) { return static_cast<std::byte>(c); });
}
static_assert(encodes_v1_to(heartbeat,
                            std::to_array<unsigned char>({0xfe, 0x09, 0x07, 0x01, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01,
                                                          0x02, 0x0c, 0x80, 0x04, 0x03, 0xe4, 0xd1})));
constexpr PARAM_SET rate_param() {
  PARAM_SET msg{.target_system = 255, .target_component = 1, .param_value = 1.5f, .param_type = MAV_PARAM_TYPE::REAL32};
  msg.param_id.set("RATE");
  return msg;
}
static_assert(encodes_v1_to(rate_param(), std::to_array<unsigned char>({0xfe, 0x17, 0x07, 0x01, 0x01, 0x17, 0x00, 0x00,
                                                                        0xc0, 0x3f, 0xff, 0x01, 0x52, 0x41, 0x54, 0x45,
                                                                        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                                                        0x00, 0x00, 0x00, 0x00, 0x09, 0xc5, 0xeb})));

// The header of a MAVLink 1 frame, and no trimming: trailing zeros are sent.
static_assert(encode_v1(heartbeat).frame().version() == mav::Version::v1);
static_assert(encode(heartbeat).frame().version() == mav::Version::v2);
static_assert(encode_v1(heartbeat).frame().sequence() == 7 && encode_v1(heartbeat).frame().incompat_flags() == 0);
static_assert(mav::source_of(encode_v1(heartbeat, {200, 9}).frame()) == mav::Address{200, 9});
static_assert(encode_v1(heartbeat).frame().message_id() == mav::id_of<HEARTBEAT>);
static_assert(!encode_v1(heartbeat).frame().is_signed() && !encode_v1(heartbeat).frame().header_target());
static_assert(encode_v1(HEARTBEAT{}).size == 6 + 9 + 2);
static_assert(mav::crc_ok(encode_v1(heartbeat).frame(), mav::message_info<HEARTBEAT>.crc_extra));
static_assert(mav::check::equal(*mav::decode<HEARTBEAT>(encode_v1(heartbeat).frame()), heartbeat));
static_assert(mav::target_of(encode_v1(rate_param()).frame(), table.find(mav::id_of<PARAM_SET>)) ==
              mav::Address{255, 1});

// Extension fields are not sent, and read as zero. STATUSTEXT has 51 bytes without them.
static_assert(mav::message_info<STATUSTEXT>.min_len == 51 && mav::message_info<STATUSTEXT>.max_len == 54);
static_assert(encode_v1(status_text()).size == 6 + 51 + 2);
// The buffer must hold the message with its extensions all the same: they are written
// there before the frame is cut. (A write beyond the buffer would not compile.)
constexpr bool v1_needs_room_for_extensions() {
  std::array<std::byte, 6 + 54 + 2> out{};
  return mav::encode_v1(status_text(), {1, 1}, 0, std::span(out).first(6 + 51 + 2)) == 0 &&
         mav::encode_v1(status_text(), {1, 1}, 0, std::span(out).first(61)) == 0 &&
         mav::encode_v1(status_text(), {1, 1}, 0, out) == 6 + 51 + 2;
}
static_assert(v1_needs_room_for_extensions());
constexpr bool extensions_are_left_out() {
  const auto back = mav::decode<STATUSTEXT>(encode_v1(status_text()).frame());
  STATUSTEXT expected = status_text();
  expected.id = 0;
  expected.chunk_seq = 0;
  return back && back->text.view() == "hello" && mav::check::equal(*back, expected);
}
static_assert(extensions_are_left_out());
// A sender that puts them into a MAVLink 1 frame all the same, as pymavlink does, is understood.
constexpr bool extensions_in_v1_are_read() {
  const Encoded full = encode(STATUSTEXT{.severity = MAV_SEVERITY::WARNING, .id = 0x1234, .chunk_seq = 5});
  Encoded e;
  e.size = mav::encode_raw_v1(mav::id_of<STATUSTEXT>, mav::message_info<STATUSTEXT>.crc_extra, full.frame().payload(),
                              {1, 1}, 7, e.bytes);
  const auto back = mav::decode<STATUSTEXT>(e.frame());
  return e.size == 6 + 54 + 2 && mav::crc_ok(e.frame(), mav::message_info<STATUSTEXT>.crc_extra) && back &&
         back->id == 0x1234 && back->chunk_seq == 5;
}
static_assert(extensions_in_v1_are_read());
// TIMESYNC has its target in extension fields: in MAVLink 1 it has none.
static_assert(encode_v1(TIMESYNC{.tc1 = 1, .ts1 = 2, .target_system = 5, .target_component = 6}).size == 6 + 16 + 2);

// What MAVLink 1 cannot say is refused: nothing is cut to fit.
static_assert(encode_v1(heartbeat, {256, 1}).size == 0);
static_assert(encode_v1(PARAM_SET{.target_system = 256}).size == 0);
static_assert(encode_v1(TIMESYNC{.target_system = 100000}).size == 0);
constexpr bool wide_ids_do_not_fit_v1() {
  using Wide = CAMERA_INFORMATION;
  std::array<std::byte, mav::max_frame_size> out{};
  return mav::message_info<Wide>.id > 255 && mav::encode_v1(Wide{}, {1, 1}, 0, out) == 0 &&
         mav::encode(Wide{}, {1, 1}, 0, out) != 0;
}
static_assert(wide_ids_do_not_fit_v1());

// A link that speaks MAVLink 1: the Sender makes such frames, counts them alike, and uses up
// no sequence number for what it cannot send. Switched over, it goes on with MAVLink 2.
constexpr bool sender_speaks_v1() {
  mav::Sender link{{1, 1}, nullptr, mav::Version::v1};
  std::array<std::byte, mav::max_frame_size> out{};
  std::size_t size = link.encode(heartbeat, out);
  auto frame = *mav::FrameView::from(std::span<const std::byte>(out).first(size));
  bool ok = size == 17 && frame.version() == mav::Version::v1 && frame.sequence() == 0 && link.next_sequence() == 1;

  size = link.encode_to({42, 7}, rate_param(), out);
  frame = *mav::FrameView::from(std::span<const std::byte>(out).first(size));
  ok = ok && frame.version() == mav::Version::v1 && frame.sequence() == 1 &&
       mav::target_of(frame, table.find(mav::id_of<PARAM_SET>)) == mav::Address{42, 7} &&
       mav::crc_ok(frame, mav::message_info<PARAM_SET>.crc_extra);

  ok = ok && link.encode_to({1000, 7}, rate_param(), out) == 0 && link.next_sequence() == 2;

  link.set_version(mav::Version::v2);
  size = link.encode_to({1000, 7}, rate_param(), out);
  frame = *mav::FrameView::from(std::span<const std::byte>(out).first(size));
  ok = ok && link.version() == mav::Version::v2 && frame.version() == mav::Version::v2 && frame.sequence() == 2 &&
       frame.header_target() == 1000u;

  // A key does not sign MAVLink 1 frames, and its timestamp does not move for them.
  mav::SigningLink signing{test_key(), 3, 1000};
  mav::Sender old_radio{{1, 1}, &signing, mav::Version::v1};
  size = old_radio.encode(heartbeat, out);
  return ok && size == 17 && signing.timestamp == 1000;
}
static_assert(sender_speaks_v1());

// The parser finds both kinds in one stream, wherever it is cut, and counts the MAVLink 1 ones.
constexpr Stream mixed_stream() {
  Stream s;
  const auto add = [&](const Encoded& e) { s.add_bytes(std::span<const std::byte>(e.bytes).first(e.size)); };
  s.add_bytes(std::to_array({std::byte{0xfe}, std::byte{0x02}, std::byte{0x33}}));  // a false start
  add(encode_v1(heartbeat));
  add(encode(status_text()));
  add(encode_v1(rate_param()));
  s.add_bytes(std::to_array({std::byte{0x11}, std::byte{0xfe}}));
  add(encode_v1(heartbeat));
  return s;
}
struct Mixed {
  std::uint64_t ids = 1;
  std::uint32_t frames = 0, v1 = 0, skipped = 0;
  constexpr bool operator==(const Mixed&) const = default;
};
constexpr Mixed mixed_frames(const Stream& stream, std::size_t cut, mav::ParserOptions options = {}) {
  const std::span<const std::byte> all(stream.bytes.data(), stream.size);
  mav::Parser parser{table, options};
  Mixed found;
  const auto on_frame = [&](const mav::Received& r) {
    found.ids = found.ids * 1000 + std::to_underlying(r.frame.message_id()) % 1000;
    found.v1 += r.frame.version() == mav::Version::v1;
  };
  parser.feed(all.first(cut), on_frame);
  parser.feed(all.subspan(cut), on_frame);
  parser.flush(on_frame);
  found.frames = parser.stats().frames;
  found.v1 = found.v1 == parser.stats().v1_frames ? found.v1 : ~0u;
  found.skipped = parser.stats().skipped_bytes;
  return found;
}
constexpr bool every_cut_finds(const Stream& stream, const Mixed& expected, mav::ParserOptions options = {}) {
  for (std::size_t cut = 0; cut <= stream.size; ++cut) {
    if (mixed_frames(stream, cut, options) != expected) {
      return false;
    }
  }
  return true;
}
static_assert(every_cut_finds(mixed_stream(), {1'000'253'023'000, 4, 3, 5}));
// Switched off, MAVLink 1 frames are noise like any other.
static_assert(every_cut_finds(mixed_stream(),
                              {1'253, 1, 0,
                               static_cast<std::uint32_t>(mixed_stream().size - encode(status_text()).size)},
                              {.mavlink1 = false}));
// Also where the parser comes upon one in the bytes it kept: here the start byte before the
// MAVLink 1 frame makes a candidate that is given up only when the data ends.
constexpr Stream kept_stream() {
  Stream s;
  s.add_bytes(std::to_array({std::byte{mav::magic_v2}}));
  Encoded e;
  e.size = mav::encode_raw_v1(mav::id_of<HEARTBEAT>, mav::message_info<HEARTBEAT>.crc_extra,
                              encode(heartbeat).frame().payload().first(4), {1, 1}, 7, e.bytes);
  s.add_bytes(std::span<const std::byte>(e.bytes).first(e.size));
  s.add(status_text());
  return s;
}
static_assert(every_cut_finds(kept_stream(), {1'000'253, 2, 1, 1}));
static_assert(every_cut_finds(kept_stream(), {1'253, 1, 0, 1 + 12}, {.mavlink1 = false}));

// A receiver with a key reports a MAVLink 1 frame as unsigned: whether to take it is the
// caller's decision, as for any unsigned frame.
constexpr bool v1_is_unsigned() {
  mav::SigningLink link{test_key(), 3, 1000};
  mav::Receiver<4> receiver{table, &link};
  const Encoded e = encode_v1(heartbeat);
  mav::SignatureStatus status = mav::SignatureStatus::not_checked;
  receiver.feed(std::span<const std::byte>(e.bytes).first(e.size),
                [&](const mav::Received& r) { status = r.signature; });
  return status == mav::SignatureStatus::unsigned_frame;
}
static_assert(v1_is_unsigned());

// Raw MAVLink 1 frames: from the payload of a MAVLink 2 frame as it came, cut short or with
// extensions, the same frame as from the struct.
constexpr bool same_frame(const Encoded& a, const Encoded& b) {
  return a.size == b.size && a.size != 0 &&
         std::ranges::equal(std::span(a.bytes).first(a.size), std::span(b.bytes).first(b.size));
}
constexpr bool raw_v1_frames() {
  const mav::Entry& text_entry = *table.find(mav::id_of<STATUSTEXT>);
  const mav::Entry& param_entry = *table.find(mav::id_of<PARAM_SET>);
  Encoded e;
  e.size = mav::encode_raw_v1(text_entry, encode(status_text()).frame().payload(), {1, 1}, 7, e.bytes);
  bool ok = same_frame(e, encode_v1(status_text()));

  const Encoded short_frame = encode(PARAM_SET{.target_system = 3});  // trimmed to a few bytes
  e = {};
  e.size = mav::encode_raw_v1(param_entry, short_frame.frame().payload(), {1, 1}, 7, e.bytes);
  ok = ok && short_frame.frame().payload_size() < 23 && e.size == 6 + 23 + 2 &&
       same_frame(e, encode_v1(PARAM_SET{.target_system = 3}));

  PARAM_SET readdressed = rate_param();
  mav::set_target(readdressed, {9, 8});
  e = {};
  e.size = mav::encode_raw_to_v1({9, 8}, param_entry, encode(rate_param()).frame().payload(), {1, 1}, 7, e.bytes);
  ok = ok && same_frame(e, encode_v1(readdressed));

  // A target in extension fields is not written, and nothing beyond the frame is touched.
  // COMMAND_ACK is 3 bytes without its extensions, and has its target 5 bytes further on.
  const mav::Entry& ack_entry = *table.find(mav::id_of<COMMAND_ACK>);
  std::array<std::byte, 6 + 3 + 2 + 5> exact{};
  ok = ok && ack_entry.target_system_offset == 8 &&
       mav::encode_raw_to_v1({9, 8}, ack_entry, {}, {1, 1}, 7, std::span(exact).first(11)) == 11 &&
       exact[14] == std::byte{0} && exact[15] == std::byte{0};

  std::array<std::byte, mav::max_frame_size> out{};
  return ok && mav::encode_raw_v1(mav::MessageId{256}, 0, {}, {1, 1}, 0, out) == 0 &&
         mav::encode_raw_v1(text_entry, {}, {256, 1}, 0, out) == 0 &&
         mav::encode_raw_to_v1({256, 1}, param_entry, {}, {1, 1}, 0, out) == 0 &&
         mav::encode_raw_to_v1({1, 1}, *table.find(mav::id_of<HEARTBEAT>), {}, {1, 1}, 0, out) == 0 &&
         mav::encode_raw_v1(text_entry, {}, {1, 1}, 0, std::span(out).first(58)) == 0;
}
static_assert(raw_v1_frames());

// Taken apart and put together, a MAVLink 1 frame is the same frame; parts that MAVLink 1
// cannot hold do not join.
constexpr bool v1_parts() {
  const Encoded e = encode_v1(rate_param());
  mav::FrameParts parts = mav::split_frame(e.frame());
  std::array<std::byte, mav::max_frame_size> out{};
  bool ok = joins_to_the_same(e) && parts.version == mav::Version::v1 && parts.signature.empty();
  parts.system = 256;
  ok = ok && mav::join_frame(parts, out) == 0;
  parts = mav::split_frame(e.frame());
  parts.id = mav::MessageId{256};
  ok = ok && mav::join_frame(parts, out) == 0;
  parts = mav::split_frame(e.frame());
  parts.incompat_flags = mav::iflag_signed;
  ok = ok && mav::join_frame(parts, out) == 0;
  parts = mav::split_frame(e.frame());
  return ok && mav::join_frame(parts, std::span(out).first(e.size - 1)) == 0 && mav::join_frame(parts, out) == e.size;
}
static_assert(v1_parts());

// One sender's sequence numbers run through both kinds of frame.
constexpr bool sequence_runs_through_both() {
  mav::Sender link{{1, 1}};
  mav::SequenceTracker<2> tracker;
  std::array<std::byte, mav::max_frame_size> out{};
  std::uint32_t lost = 0;
  for (int i = 0; i < 6; ++i) {
    link.set_version(i % 2 ? mav::Version::v1 : mav::Version::v2);
    const std::size_t size = link.encode(heartbeat, out);
    const mav::FrameView frame = *mav::FrameView::from(std::span<const std::byte>(out).first(size));
    lost += tracker.note(mav::source_of(frame), frame.sequence());
  }
  return lost == 0;
}
static_assert(sequence_runs_through_both());

}  // namespace

int main() {}
