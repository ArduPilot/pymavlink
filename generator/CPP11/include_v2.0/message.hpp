
#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <string>
#include <iostream>

#ifndef MAVLINK_HELPER
#define MAVLINK_HELPER static inline
#endif

/*
  Opt-in compile-time diagnostics for MAVLink messages and MAV_CMD/enum
  entries flagged in the XML as work-in-progress, deprecated or superseded.
  Kept in sync with the equivalent block in protocol.h (not #include-d here,
  since its typed declarations assume the un-namespaced C build). See
  protocol.h for usage/severity guidance. These are function-only macros:
  they never annotate the C++11 message struct itself (see
  MAVLINK_MSG_TYPE_* below for that), but they do still apply to the plain
  C pack/encode/send/decode helper functions that TEST_INTEROP builds pull
  in from mavlink.h alongside this header. An enum's MAVLINK_ENUM_* macro
  is applied to the enum class and to each entry that enum declaration
  contains; an entry flagged itself also carries its own macro. When an
  enum is extended in another XML file, each entry carries only the flags
  of the declaration it came from, and the enum class carries only the
  flags every declaration has: an entry is always named through its enum
  class (E::ENTRY), so a flag on the enum class would be reported for the
  entries of an unflagged declaration too. Unlike in C, declaring a
  variable of such an enum type is therefore not diagnosed.
  Limitations: message fields holding enum values are plain integers, so
  using a flagged enum only through a message field is not diagnosed. A
  clean build therefore does not prove that no flagged enum is used. Only
  the C and C++11 generators emit these macros.
*/
#ifndef MAVLINK_WIP
#define MAVLINK_WIP
#endif
#ifndef MAVLINK_DEPRECATED
#define MAVLINK_DEPRECATED
#endif
#ifndef MAVLINK_SUPERSEDED
#define MAVLINK_SUPERSEDED
#endif
#ifndef MAVLINK_ENUM_WIP
#define MAVLINK_ENUM_WIP
#endif
#ifndef MAVLINK_ENUM_DEPRECATED
#define MAVLINK_ENUM_DEPRECATED
#endif
#ifndef MAVLINK_ENUM_SUPERSEDED
#define MAVLINK_ENUM_SUPERSEDED
#endif

/*
  Type-only counterparts of the three MAVLINK_* macros above, applied to
  the C++11 message struct itself (e.g. "struct MAVLINK_MSG_TYPE_WIP Ping
  : mavlink::Message"). A struct/class is not a function, so GCC's
  function-only warning()/error() attributes cannot be used here -- as
  with MAVLINK_ENUM_WIP/DEPRECATED/SUPERSEDED, only deprecated/unavailable
  are valid. The standard [[deprecated("...")]] spelling needs C++14 on a
  struct and C++17 on an enum entry (clang -pedantic warns about it under
  -std=c++11, an error with -pedantic-errors or -Werror), so these
  examples use the GNU attributes, e.g.:

    // unavailable() requires clang or GCC >= 12 (see protocol.h): guard it,
    // or just use deprecated() unconditionally if you don't need the harder
    // failure and want to support older GCC too.
    #if defined(__clang__) || (defined(__GNUC__) && __GNUC__ >= 12)
    #define MAVLINK_MSG_TYPE_WIP         __attribute__((unavailable("MAVLink WIP message used")))
    #else
    #define MAVLINK_MSG_TYPE_WIP         __attribute__((deprecated("MAVLink WIP message used")))
    #endif
    #define MAVLINK_MSG_TYPE_DEPRECATED  __attribute__((deprecated("MAVLink deprecated message used")))
    #define MAVLINK_MSG_TYPE_SUPERSEDED  // leave undefined/empty: still fully supported
*/
#ifndef MAVLINK_MSG_TYPE_WIP
#define MAVLINK_MSG_TYPE_WIP
#endif
#ifndef MAVLINK_MSG_TYPE_DEPRECATED
#define MAVLINK_MSG_TYPE_DEPRECATED
#endif
#ifndef MAVLINK_MSG_TYPE_SUPERSEDED
#define MAVLINK_MSG_TYPE_SUPERSEDED
#endif

/*
  Generated gtestsuite.hpp instantiates every message type, including
  flagged ones, to round-trip test it - that self-reference must not
  itself warn/error under MAVLINK_MSG_TYPE_DEPRECATED/_SUPERSEDED, the
  same reasoning and mechanism as MAVLINK_DEPRECATED_CALL_BEGIN/END in
  protocol.h. This only silences the diagnostic for that one internal
  use; a real caller instantiating the type directly still gets it.
*/
// BEGIN pushes the diagnostic state and END pops it, so override both or
// neither: a default END without its BEGIN pops a state never pushed.
#if !defined(MAVLINK_DEPRECATED_CALL_BEGIN) && !defined(MAVLINK_DEPRECATED_CALL_END)
# if defined(__GNUC__) || defined(__clang__)
#  define MAVLINK_DEPRECATED_CALL_BEGIN \
    _Pragma("GCC diagnostic push") \
    _Pragma("GCC diagnostic ignored \"-Wdeprecated-declarations\"")
#  define MAVLINK_DEPRECATED_CALL_END _Pragma("GCC diagnostic pop")
# else
#  define MAVLINK_DEPRECATED_CALL_BEGIN
#  define MAVLINK_DEPRECATED_CALL_END
# endif
#elif !defined(MAVLINK_DEPRECATED_CALL_BEGIN) || !defined(MAVLINK_DEPRECATED_CALL_END)
# error "define both MAVLINK_DEPRECATED_CALL_BEGIN and MAVLINK_DEPRECATED_CALL_END, or neither"
#endif

/*
  WIP is different from deprecated/superseded above: if MAVLINK_MSG_TYPE_WIP
  is defined as unavailable() (the closest strict option, since error() is
  function-only), then unlike deprecated(), neither GCC nor clang lets a diagnostic pragma silence
  unavailable() - MAVLINK_DEPRECATED_CALL_BEGIN/END above cannot make a
  WIP struct's self-test instantiation safe the way they do for
  deprecated/superseded. deprecated() on MAVLINK_MSG_TYPE_WIP (like the
  GCC < 12 fallback documented above) is still pragma-suppressible and
  needs nothing extra - the suite builds clean and all tests still run.
  So if, and only if, you both (a) define MAVLINK_MSG_TYPE_WIP to
  unavailable() (or any other form a diagnostic pragma can't silence)
  and (b) build the generated gtestsuite.hpp, define
  MAVLINK_TESTSUITE_SKIP_WIP too, to drop the round-trip/interop tests
  for WIP-flagged messages - there is no way to keep them and build
  cleanly in that specific combination. Nothing needs to be #defined here:
  gtestsuite.hpp only checks whether you've defined it, so its absence
  (the default) keeps full test coverage, matching every other
  generated header's default of "nothing changes until you opt in".
*/

#define MAVLINK_USE_CXX_NAMESPACE	// put C-lib into namespace
#include "mavlink_types.h"

#define  _MAVLINK_CONVERSIONS_H_	// do not include mavlink_conversions.h
#define MAVLINK_GET_MSG_ENTRY		// user should provide mavlink_get_msg_entry()
namespace mavlink {
/**
 * Return message entry data for msgid.
 *
 * @note user of MAVLink library should provide
 *       implementation for this function.
 *       Use mavlink::<dialect-name>::MESSAGE_ENTRIES array to make hash map.
 *
 * @returns nullptr  if message is unknown
 */
const mavlink_msg_entry_t *mavlink_get_msg_entry(uint32_t msgid);
} // namespace mavlink

#include "mavlink_helpers.h"

#include "msgmap.hpp"

namespace mavlink {

//! Message ID type
using msgid_t = uint32_t;

/**
 * MAVLink Message base class.
 */
struct Message {
	static constexpr msgid_t MSG_ID{UINT32_MAX};
	static constexpr uint8_t LENGTH{0};
	static constexpr uint8_t MIN_LENGTH{0};
	static constexpr uint8_t CRC_EXTRA{0};
	static constexpr auto NAME = "BASE";

	struct Info {
		msgid_t id;
		uint8_t length;
		uint8_t min_length;
		uint8_t crc_extra;
	};

	/**
	 * Get NAME constant. Helper for overloaded class access.
	 */
	virtual std::string get_name(void) const = 0;

	/**
	 * Get info needed for mavlink_finalize_message_xxx()
	 */
	virtual Info get_message_info(void) const = 0;

	/**
	 * Make YAML-string from message content.
	 */
	virtual std::string to_yaml(void) const = 0;

	/**
	 * Serialize message.
	 *
	 * @param[out] map
	 */
	virtual void serialize(MsgMap &map) const = 0;

	/**
	 * Deserialize message.
	 *
	 * @param[in] map
	 */
	virtual void deserialize(MsgMap &msp) = 0;

    virtual uint32_t get_target_system() const { return 0; }

    /** Serialize and finalize without narrowing the target to its payload byte. */
    mavlink_message_t pack(uint32_t system_id, uint8_t component_id, uint8_t channel = 0) const
    {
        mavlink_message_t packet {};
        MsgMap map(packet);
        serialize(map);
        const auto info = get_message_info();
        if (mavlink_finalize_message_chan_target(&packet, system_id, component_id, channel,
                info.min_length, info.length, info.crc_extra, get_target_system()) == 0) {
            throw std::runtime_error("Wide system IDs require MAVLink2");
        }
        return packet;
    }
};

/**
 * Converts std::array<char, N> to std::string.
 *
 * Array treated as null-terminated string up to _N chars.
 */
template<size_t _N>
std::string to_string(const std::array<char, _N> &a)
{
	return std::string(a.data(), strnlen(a.data(), a.size()));
}

/**
 * Convert std::array to comma separated string
 */
template<typename _T, size_t _N>
std::string to_string(const std::array<_T, _N> &a)
{
	std::stringstream ss;
	bool first = true;

	for (auto const &v : a) {
		if (first) {
			first = false;
		} else {
			ss << ", ";
		}

		// +v treated as 0+v, it's safe for all types,
		// but force int8_t/uint8_t to be print as number.
		ss << +v;
	}

	return ss.str();
}

namespace impl {

template<typename _T>
void set_string_n(std::array<_T, 0> &, const std::string &, size_t)
{
}

template<typename _T, size_t _N>
void set_string_n(std::array<_T, _N> &a, const std::string &s, size_t max_len)
{
	static_assert(sizeof(_T) == 1, "set_string requires 1-byte element type");
	size_t copy_len = std::min(s.size(), std::min(max_len, a.size()));
	if (copy_len > 0) {
		const void *nul = std::memchr(s.data(), '\0', copy_len);
		if (nul != nullptr) {
			copy_len = static_cast<size_t>(static_cast<const char *>(nul) - s.data());
		}
		if (copy_len > 0) {
			std::memcpy(a.data(), s.data(), copy_len);
		}
	}
	if (copy_len < a.size()) {
		std::memset(a.data() + copy_len, 0, a.size() - copy_len);
	}
}

} // namespace impl

/**
 * Set std::string value to std::array<char, N> (may be not null-terminated)
 *
 * @param[out] a
 * @param[in]  s
 */
template<size_t _N>
void set_string(std::array<char, _N> &a, const std::string &s)
{
	impl::set_string_n(a, s, a.size());
}

/**
 * Set std::string value to std::array<uint8_t, N> (may be not null-terminated)
 *
 * @param[out] a
 * @param[in]  s
 */
template<size_t _N>
void set_string(std::array<uint8_t, _N> &a, const std::string &s)
{
	impl::set_string_n(a, s, a.size());
}

/**
 * Set std::string value to std::array<char, N> (always null-terminated)
 *
 * @param[out] a
 * @param[in]  s
 */
template<size_t _N>
void set_string_z(std::array<char, _N> &a, const std::string &s)
{
	static_assert(_N > 0, "set_string_z requires a non-empty array");
	impl::set_string_n(a, s, a.size() - 1);
}

/**
 * Set std::string value to std::array<uint8_t, N> (always null-terminated)
 *
 * @param[out] a
 * @param[in]  s
 */
template<size_t _N>
void set_string_z(std::array<uint8_t, _N> &a, const std::string &s)
{
	static_assert(_N > 0, "set_string_z requires a non-empty array");
	impl::set_string_n(a, s, a.size() - 1);
}

} // namespace mavlink
