// Annotations the generator puts on messages, enums and fields.
// They are plain data; the library reads them by reflection.
#pragma once

#include <cstdint>

namespace mav {

// On a message struct.
struct message {
  std::uint32_t id;
  std::uint8_t crc_extra;
  std::uint8_t min_len;  // payload length without extension fields
  std::uint8_t max_len;  // payload length with all fields
};

// On every field: where it sits in the payload.
struct wire {
  std::uint8_t offset;
};

struct extension_t {};
struct target_system_t {};
struct target_component_t {};
struct bitmask_t {};

// Field comes after <extensions/> in the XML.
inline constexpr extension_t extension{};
// Field is the target system. It is 32 bits wide in the struct and one byte in the payload;
// a target above 255 travels in the extended header (MAVLINK_IFLAG_TARGET32).
inline constexpr target_system_t target_system{};
inline constexpr target_component_t target_component{};
// Enum is a set of flags.
inline constexpr bitmask_t bitmask{};

}  // namespace mav
