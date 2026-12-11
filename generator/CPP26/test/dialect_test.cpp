// Tests of generated code for a whole dialect (common, with standard and minimal), against
// the C library generated from the same XML.
//
// Compile time: for every message, the generated layout annotations and CRC_EXTRA agree with
// what reflection derives from the struct.
// Run time: the entry table equals the C library's; and for every message, random payloads
// framed by the C library decode and re-encode to the same bytes.
#include <common/mavlink.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <meta>
#include <span>
#include <utility>

#include "common.hpp"
#include "mav/check.hpp"
#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/features.hpp"

// Look-ups by name reach the dialects that common includes; the macros come with the header.
static_assert(mav::has_message<^^mavlink::common, "HEARTBEAT">);  // defined in minimal
static_assert(mav::has_message<^^mavlink::common, "TIMESYNC"> && !mav::has_message<^^mavlink::minimal, "TIMESYNC">);
static_assert(mav::has_enum<^^mavlink::common, "MAV_TYPE"> && !mav::has_message<^^mavlink::common, "NO_SUCH">);
static_assert(mav::has_field<mavlink::common::HEARTBEAT, "custom_mode">);
#if !defined(MAVLINK_HAS_HEARTBEAT) || !defined(MAVLINK_HAS_HEARTBEAT_custom_mode) || !defined(MAVLINK_HAS_TIMESYNC_tc1)
#error "feature macros are missing"
#endif
#if defined(MAVLINK_HAS_NO_SUCH) || defined(MAVLINK_HAS_HEARTBEAT_no_such)
#error "feature macros that should not exist"
#endif

namespace {

template <std::meta::info Dialect>
consteval bool annotations_ok() {
  template for (constexpr std::meta::info type : mav::dialect_messages<Dialect>) {
    using M = typename[:type:];
    if (!mav::check::layout_matches<M>() || mav::check::crc_extra<M>() != mav::message_info<M>.crc_extra) {
      return false;
    }
  }
  return true;
}

#ifndef SKIP_ANNOTATION_CHECK
static_assert(annotations_ok<^^mavlink::minimal>());
static_assert(annotations_ok<^^mavlink::standard>());
static_assert(annotations_ok<^^mavlink::common>());
#endif

// A message reached through the dialect that includes its own is the same type.
static_assert(std::is_same_v<mavlink::common::HEARTBEAT, mavlink::minimal::HEARTBEAT>);
static_assert(std::is_same_v<mavlink::common::MAV_TYPE, mavlink::minimal::MAV_TYPE>);

int failures = 0;

void expect(bool ok, const char* what, const char* name) {
  if (!ok && ++failures <= 20) {
    std::printf("FAIL %s: %s\n", name, what);
  }
}

struct Random {
  std::uint64_t state = 0x853c49e6748fea9b;

  std::uint64_t next() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
  }
};

void compare_tables() {
  static const mavlink_msg_entry_t c_table[] = MAVLINK_MESSAGE_CRCS;
  constexpr std::span<const mav::Entry> ours = mavlink::common::entries();
  expect(ours.size() == std::size(c_table), "another number of messages than the C table", "table");
  for (const mav::Entry& e : ours) {
    const mavlink_msg_entry_t* c = mavlink_get_msg_entry(std::to_underlying(e.id));
    char name[32];
    std::snprintf(name, sizeof name, "message %u", static_cast<unsigned>(std::to_underlying(e.id)));
    expect(c != nullptr, "not in the C table", name);
    if (c == nullptr) {
      continue;
    }
    const bool c_system = c->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_SYSTEM;
    const bool c_component = c->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_COMPONENT;
    expect(c->crc_extra == e.crc_extra && c->min_msg_len == e.min_len && c->max_msg_len == e.max_len,
           "CRC_EXTRA or lengths differ", name);
    expect(c_system == e.has_target_system && (!c_system || c->target_system_ofs == e.target_system_offset),
           "target system differs", name);
    expect(
        c_component == e.has_target_component && (!c_component || c->target_component_ofs == e.target_component_offset),
        "target component differs", name);
  }
}

// Random payloads of M, framed by the C library, through our decoder and encoder.
template <class M>
void round_trip(Random& r) {
  constexpr mav::message info = mav::message_info<M>;
  const char* const name = std::meta::identifier_of(^^M).data();
  for (int i = 0; i < 200; ++i) {
    mavlink_message_t c{};
    c.msgid = info.id;
    std::uint8_t* payload = reinterpret_cast<std::uint8_t*>(_MAV_PAYLOAD_NON_CONST(&c));
    // Random bytes, with a zero tail of random length so that truncation happens often.
    const std::size_t filled = info.max_len ? r.next() % (info.max_len + 1) : 0;
    for (std::size_t k = 0; k < filled; ++k) {
      payload[k] = static_cast<std::uint8_t>(r.next() % 4 ? r.next() : 0);
    }
    const std::uint32_t system = r.next() % 2 ? r.next() % 256 : static_cast<std::uint32_t>(r.next());
    const std::uint8_t component = static_cast<std::uint8_t>(r.next());
    const std::uint8_t sequence = mavlink_get_channel_status(MAVLINK_COMM_0)->current_tx_seq;
    mavlink_finalize_message_buffer_target(&c, system, component, mavlink_get_channel_status(MAVLINK_COMM_0),
                                           info.min_len, info.max_len, info.crc_extra, 0);
    std::uint8_t c_bytes[MAVLINK_MAX_PACKET_LEN];
    const std::size_t c_size = mavlink_msg_to_send_buffer(c_bytes, &c);

    const auto frame = mav::FrameView::from(std::as_bytes(std::span(c_bytes, c_size)));
    expect(frame.has_value() && mav::crc_ok(*frame, info.crc_extra), "C frame not accepted", name);
    if (!frame) {
      continue;
    }
    const auto decoded = mav::decode<M>(*frame);
    std::array<std::byte, mav::max_frame_size> ours{};
    const std::size_t size = decoded ? mav::encode(*decoded, {system, component}, sequence, ours) : 0;
    expect(size == c_size && std::memcmp(ours.data(), c_bytes, c_size) == 0, "decode and encode changed the frame",
           name);
  }
}

template <std::meta::info Dialect>
int round_trip_all(Random& r) {
  int count = 0;
  template for (constexpr std::meta::info type : mav::dialect_messages<Dialect>) {
    round_trip<typename[:type:]>(r);
    ++count;
  }
  return count;
}

}  // namespace

int main() {
  compare_tables();
  Random r;
  const int messages = round_trip_all<^^mavlink::minimal>(r) + round_trip_all<^^mavlink::standard>(r) +
                       round_trip_all<^^mavlink::common>(r);
  std::printf("%d messages, 200 random frames each; %d failures\n", messages, failures);
  return failures != 0;
}
