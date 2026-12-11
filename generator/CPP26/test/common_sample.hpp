// Hand-written stand-in for generator output: a few messages of the common dialect.
// Offsets, lengths and CRC_EXTRA are what mavgen computes for them.
// clang-format does not know C++26 annotations yet and would pull them apart:
// clang-format off
#pragma once

#include <array>
#include <cstdint>
#include <meta>

#include "mav/annotations.hpp"
#include "mav/types.hpp"

namespace mavlink::common {

enum class MAV_TYPE : std::uint8_t { GENERIC = 0, FIXED_WING = 1, QUADROTOR = 2 };
enum class MAV_AUTOPILOT : std::uint8_t { GENERIC = 0, ARDUPILOTMEGA = 3, PX4 = 12 };
enum class [[=mav::bitmask]] MAV_MODE_FLAG : std::uint8_t { CUSTOM_MODE_ENABLED = 1, SAFETY_ARMED = 128 };
enum class MAV_STATE : std::uint8_t { UNINIT = 0, STANDBY = 3, ACTIVE = 4 };
enum class MAV_SEVERITY : std::uint8_t { EMERGENCY = 0, WARNING = 4, INFO = 6 };
enum class MAV_PARAM_TYPE : std::uint8_t { UINT8 = 1, REAL32 = 9 };

struct [[=mav::message{.id = 0, .crc_extra = 50, .min_len = 9, .max_len = 9}]] HEARTBEAT {
  [[=mav::wire{4}]] MAV_TYPE type;
  [[=mav::wire{5}]] MAV_AUTOPILOT autopilot;
  [[=mav::wire{6}]] MAV_MODE_FLAG base_mode;
  [[=mav::wire{0}]] std::uint32_t custom_mode;
  [[=mav::wire{7}]] MAV_STATE system_status;
  [[=mav::wire{8}]] std::uint8_t mavlink_version;
};

struct [[=mav::message{.id = 23, .crc_extra = 168, .min_len = 23, .max_len = 23}]] PARAM_SET {
  [[=mav::wire{4}, =mav::target_system]] mav::SystemId target_system;
  [[=mav::wire{5}, =mav::target_component]] mav::ComponentId target_component;
  [[=mav::wire{6}]] mav::chars<16> param_id;
  [[=mav::wire{0}]] float param_value;
  [[=mav::wire{22}]] MAV_PARAM_TYPE param_type;
};

struct [[=mav::message{.id = 31, .crc_extra = 246, .min_len = 32, .max_len = 48}]] ATTITUDE_QUATERNION {
  [[=mav::wire{0}]] std::uint32_t time_boot_ms;
  [[=mav::wire{4}]] float q1;
  [[=mav::wire{8}]] float q2;
  [[=mav::wire{12}]] float q3;
  [[=mav::wire{16}]] float q4;
  [[=mav::wire{20}]] float rollspeed;
  [[=mav::wire{24}]] float pitchspeed;
  [[=mav::wire{28}]] float yawspeed;
  [[=mav::wire{32}, =mav::extension]] std::array<float, 4> repr_offset_q;
};

struct [[=mav::message{.id = 111, .crc_extra = 34, .min_len = 16, .max_len = 18}]] TIMESYNC {
  [[=mav::wire{0}]] std::int64_t tc1;
  [[=mav::wire{8}]] std::int64_t ts1;
  [[=mav::wire{16}, =mav::extension, =mav::target_system]] mav::SystemId target_system;
  [[=mav::wire{17}, =mav::extension, =mav::target_component]] mav::ComponentId target_component;
};

struct [[=mav::message{.id = 253, .crc_extra = 83, .min_len = 51, .max_len = 54}]] STATUSTEXT {
  [[=mav::wire{0}]] MAV_SEVERITY severity;
  [[=mav::wire{1}]] mav::chars<50> text;
  [[=mav::wire{51}, =mav::extension]] std::uint16_t id;
  [[=mav::wire{53}, =mav::extension]] std::uint8_t chunk_seq;
};

// As the generator writes it: this dialect and those it includes.
inline constexpr std::array dialects{^^mavlink::common};

}  // namespace mavlink::common
