// Compile-time tests. If this file compiles, they pass.
#include <array>
#include <cstddef>
#include <span>

#include "common_sample.hpp"
#include "mav/check.hpp"
#include "mav/codec.hpp"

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
static_assert(encode(heartbeat).frame().message_id() == 0);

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

}  // namespace

int main() {}
