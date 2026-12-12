/// @file
/// Annotations the generator puts on messages, enums and fields.
///
/// They are plain data. The library reads them by reflection (see reflect.hpp) and finds
/// fields by annotation, never by name. A generated message looks like this:
///
///     struct [[=mav::message{.id = 111, .crc_extra = 34, .min_len = 16, .max_len = 18}]] TIMESYNC {
///       [[=mav::wire{0}]] std::int64_t tc1;
///       [[=mav::wire{8}]] std::int64_t ts1;
///       [[=mav::wire{16}, =mav::extension, =mav::target_system]] mav::SystemId target_system;
///       [[=mav::wire{17}, =mav::extension, =mav::target_component]] mav::ComponentId target_component;
///     };
///
/// The struct keeps the field order of the XML; mav::wire says where each field goes in the
/// payload, which is in another order (largest element first, extensions last).
#pragma once

// Every generated header and every header of the library that uses reflection comes through
// here, so this is where a compiler that cannot build them is told so in one line.
#if !defined(__cpp_impl_reflection)
#error "mav: C++26 reflection is needed: GCC 16.2 or later with -std=c++26 -freflection"
#elif defined(__GNUC__) && !defined(__clang__) && (__GNUC__ < 16 || (__GNUC__ == 16 && __GNUC_MINOR__ < 2))
#error "mav: GCC 16.2 or later is needed; this is an earlier GCC"
#endif

#include <cstdint>

namespace mav {

/// On a message struct: what identifies the message on the wire.
struct message {
  std::uint32_t id;        ///< Message ID, 24 bits.
  std::uint8_t crc_extra;  ///< Checksum seed derived from the message definition.
  std::uint8_t min_len;    ///< Payload length without extension fields.
  std::uint8_t max_len;    ///< Payload length with all fields.
};

/// On every field: where it sits in the payload.
struct wire {
  std::uint8_t offset;  ///< Offset of the field's first byte in the payload.
};

/// @name Types of the tags below
/// A tag is a value of its own type, so that reflection can ask for it by type.
/// @{
struct extension_t {};
struct target_system_t {};
struct target_component_t {};
struct bitmask_t {};
struct secret_t {};
/// @}

/// Field comes after `<extensions/>` in the XML.
inline constexpr extension_t extension{};
/// Field is the target system. It is 32 bits wide in the struct and one byte in the payload;
/// a target above 255 travels in the extended header (MAVLINK_IFLAG_TARGET32).
inline constexpr target_system_t target_system{};
/// Field is the target component.
inline constexpr target_component_t target_component{};
/// Enum is a set of flags.
inline constexpr bitmask_t bitmask{};
/// Field holds a key or a password. Text output (mav/text.hpp) does not write its value unless
/// it is asked to. The XML has no such mark: the generator knows these fields by name.
inline constexpr secret_t secret{};

/// @name What the definitions say about the standing of a message, an enum or an enum entry
/// Read them with mav::marks_of() (mav/reflect.hpp).
/// @{

/// It should not be used any more and may be removed.
struct deprecated {
  char since[8];         ///< Year and month, as "2020-06".
  char replaced_by[64];  ///< What to use in its place, or empty. Text over 63 characters is cut.
};

/// There is something better in its place, but it stays supported.
struct superseded {
  char since[8];         ///< Year and month, as "2020-06".
  char replaced_by[64];  ///< What to use in its place, or empty. Text over 63 characters is cut.
};

struct wip_t {};
/// Work in progress: it may change or go away.
inline constexpr wip_t wip{};

/// @}

}  // namespace mav

/// @name Warnings for what is marked
/// The generated headers put these macros on what the definitions mark. They are empty, so
/// that new definitions do not add warnings to a program that built without. A program
/// that wants to hear where it names something marked defines MAV_WARN_DEPRECATED,
/// MAV_WARN_SUPERSEDED or MAV_WARN_WIP, in every file alike; each makes its kind
/// `[[deprecated]]`, which the compiler reports with -Wdeprecated-declarations.
/// @{
#ifdef MAV_WARN_DEPRECATED
#define MAV_DEPRECATED(text) [[deprecated(text)]]
#else
#define MAV_DEPRECATED(text)
#endif
#ifdef MAV_WARN_SUPERSEDED
#define MAV_SUPERSEDED(text) [[deprecated(text)]]
#else
#define MAV_SUPERSEDED(text)
#endif
#ifdef MAV_WARN_WIP
#define MAV_WIP [[deprecated("work in progress: it may change or go away")]]
#else
#define MAV_WIP
#endif
/// @}

namespace mav {}  // namespace mav
