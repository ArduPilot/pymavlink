// Compile-time tests. If this file compiles, they pass.
#include <array>
#include <cstddef>
#include <span>
#include <utility>

#include "common_sample.hpp"
#include "mav/check.hpp"
#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/parser.hpp"

namespace {

using namespace mavlink::common;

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
constexpr Encoded encode(const M& msg, mav::Sender from = {1, 1}) {
  Encoded e;
  e.size = mav::encode(msg, from, 7, e.bytes);
  return e;
}

// encode -> decode gives the message back, and the CRC holds.
template <class M>
constexpr bool round_trips(const M& msg, mav::Sender from = {1, 1}) {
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
static_assert(encodes_to(heartbeat, std::to_array<unsigned char>({
    0xfd, 0x09, 0x00, 0x00, 0x07, 0x01, 0x01, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01, 0x02, 0x0c,
    0x80, 0x04, 0x03, 0xba, 0xd0})));
static_assert(encodes_to(
    ATTITUDE_QUATERNION{.time_boot_ms = 0x0a0b0c0d, .q1 = 1.0f, .q4 = -0.5f, .repr_offset_q = {0, 0, 0, 2.5f}},
    std::to_array<unsigned char>({
        0xfd, 0x30, 0x00, 0x00, 0x07, 0x01, 0x01, 0x1f, 0x00, 0x00, 0x0d, 0x0c, 0x0b, 0x0a, 0x00, 0x00,
        0x80, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xbf, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x40, 0x18, 0x87})));
static_assert(encodes_to(
    TIMESYNC{.tc1 = -2, .ts1 = 0x0102030405060708, .target_system = 100000, .target_component = 9},
    std::to_array<unsigned char>({
        0xfd, 0x12, 0x04, 0x00, 0x07, 0x01, 0x01, 0x6f, 0x00, 0x00, 0xa0, 0x86, 0x01, 0x00, 0xfe, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xff, 0x09,
        0xb0, 0x32})));

// Zero truncation on encode: trailing zeros go, one byte always stays.
static_assert(encode(TIMESYNC{.tc1 = 1, .ts1 = 2, .target_system = 0, .target_component = 0}).frame().payload_size() == 9);
static_assert(encode(TIMESYNC{.tc1 = 1, .ts1 = 2, .target_system = 5, .target_component = 0}).frame().payload_size() == 17);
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
  bool ok = s.set("abcd") && s.view() == "abcd";        // exactly N: no terminator
  ok = ok && !s.set("abcde") && s.view() == "abcd";     // cut
  ok = ok && !s.set_z("abcd") && s.view() == "abc";     // always terminated: N-1
  ok = ok && s.set("a") && s.data[1] == '\0' && s.data[3] == '\0';  // tail zero-filled
  return ok;
}
static_assert(string_setters());

// Arrays, floats and a target that fits one byte.
static_assert(round_trips(ATTITUDE_QUATERNION{.time_boot_ms = 5, .q1 = 1.0f, .q4 = -0.5f, .repr_offset_q = {0, 0, 0, 2.5f}}));
constexpr PARAM_SET param_set() {
  PARAM_SET msg{.target_system = 255, .target_component = 1, .param_value = 3.25f, .param_type = MAV_PARAM_TYPE::REAL32};
  msg.param_id.set("SIXTEEN_CHARS_ID");
  return msg;
}
static_assert(round_trips(param_set()));
static_assert(encode(param_set()).frame().incompat_flags() == 0);  // 255 fits: no header target

// Decoding the wrong message is an error, a too-small buffer encodes nothing.
static_assert(!mav::decode<TIMESYNC>(encode(heartbeat).frame()));
constexpr bool small_buffer_is_refused() {
  std::array<std::byte, 20> small{};
  return mav::encode(heartbeat, {1, 1}, 0, small) == 0;
}
static_assert(small_buffer_is_refused());

// Entry table, built by reflecting over the dialect namespace.
constexpr std::span<const mav::Entry> entries = mav::dialect_entries<^^mavlink::common>;
static_assert(entries.size() == 5);
static_assert(entries[0].id == mav::id_of<HEARTBEAT> && entries[1].id == mav::id_of<PARAM_SET> &&
              entries[2].id == mav::id_of<ATTITUDE_QUATERNION> && entries[3].id == mav::id_of<TIMESYNC> &&
              entries[4].id == mav::id_of<STATUSTEXT>);
static_assert(mav::id_of<STATUSTEXT> == mav::MessageId{253});
static_assert(mav::entries_of<STATUSTEXT, HEARTBEAT>[0].id == mav::id_of<HEARTBEAT>);  // sorted, whatever the order given
static_assert(!mav::entry_of<HEARTBEAT>.has_target_system);
static_assert(mav::entry_of<TIMESYNC>.has_target_system && mav::entry_of<TIMESYNC>.target_system_offset == 16);
static_assert(mav::entry_of<TIMESYNC>.has_target_component && mav::entry_of<TIMESYNC>.target_component_offset == 17);
static_assert(mav::entry_of<PARAM_SET>.crc_extra == 168 && mav::entry_of<PARAM_SET>.max_len == 23);
constexpr mav::Table table{entries};
static_assert(table.find(mav::id_of<TIMESYNC>)->crc_extra == 34);
static_assert(table.find(mav::MessageId{1}) == nullptr && table.find(mav::MessageId{254}) == nullptr);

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

}  // namespace

int main() {}
