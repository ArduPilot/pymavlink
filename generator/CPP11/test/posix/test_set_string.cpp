/*
  Unit tests for mavlink::set_string and mavlink::set_string_z on both
  std::array<char, N> and std::array<uint8_t, N>, including generated
  CAMERA_INFORMATION string fields (issue #1124).
*/

#include <array>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <type_traits>
#include <utility>

#include "common.hpp"

#define CHECK(cond)                                                          \
	do {                                                                 \
		if (!(cond)) {                                               \
			std::cerr << __FILE__ << ":" << __LINE__             \
				  << ": check failed: " #cond << std::endl;  \
			std::exit(1);                                        \
		}                                                            \
	} while (0)

namespace {

template<typename Array, typename = void>
struct can_set_string : std::false_type {};

template<typename Array>
struct can_set_string<
	Array,
	decltype(mavlink::set_string(std::declval<Array &>(), std::declval<const std::string &>()))
> : std::true_type {};

template<typename Array, typename = void>
struct can_set_string_z : std::false_type {};

template<typename Array>
struct can_set_string_z<
	Array,
	decltype(mavlink::set_string_z(std::declval<Array &>(), std::declval<const std::string &>()))
> : std::true_type {};

// Only char and uint8_t arrays should match set_string / set_string_z.
static_assert(can_set_string<std::array<char, 4>>::value, "");
static_assert(can_set_string<std::array<uint8_t, 4>>::value, "");
static_assert(!can_set_string<std::array<int8_t, 4>>::value, "");
static_assert(!can_set_string<std::array<uint16_t, 4>>::value, "");
static_assert(!can_set_string<std::array<int, 4>>::value, "");
static_assert(!can_set_string<std::array<float, 4>>::value, "");

static_assert(can_set_string_z<std::array<char, 4>>::value, "");
static_assert(can_set_string_z<std::array<uint8_t, 4>>::value, "");
static_assert(!can_set_string_z<std::array<int8_t, 4>>::value, "");
static_assert(!can_set_string_z<std::array<uint16_t, 4>>::value, "");
static_assert(!can_set_string_z<std::array<int, 4>>::value, "");
static_assert(!can_set_string_z<std::array<float, 4>>::value, "");

template<typename T>
T byte_val(unsigned char v)
{
	return static_cast<T>(v);
}

template<typename T>
void test_string_helpers()
{
	// Shorter string must copy bytes and zero-pad over dirty buffer contents.
	{
		std::array<T, 8> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string(buf, std::string("abc"));
		const std::array<T, 8> expected{{
			byte_val<T>('a'), byte_val<T>('b'), byte_val<T>('c'),
			0, 0, 0, 0, 0
		}};
		CHECK(buf == expected);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z(buf, std::string("abc"));
		CHECK(buf == expected);
	}

	// Exact-length string: set_string fills all N bytes; set_string_z reserves the last byte for NUL.
	{
		std::array<T, 4> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string(buf, std::string("abcd"));
		const std::array<T, 4> expected_raw{{
			byte_val<T>('a'), byte_val<T>('b'), byte_val<T>('c'), byte_val<T>('d')
		}};
		CHECK(buf == expected_raw);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z(buf, std::string("abcd"));
		const std::array<T, 4> expected_z{{
			byte_val<T>('a'), byte_val<T>('b'), byte_val<T>('c'), 0
		}};
		CHECK(buf == expected_z);
	}

	// Overflowing string must truncate cleanly.
	{
		std::array<T, 4> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string(buf, std::string("abcdefgh"));
		const std::array<T, 4> expected_raw{{
			byte_val<T>('a'), byte_val<T>('b'), byte_val<T>('c'), byte_val<T>('d')
		}};
		CHECK(buf == expected_raw);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z(buf, std::string("abcdefgh"));
		const std::array<T, 4> expected_z{{
			byte_val<T>('a'), byte_val<T>('b'), byte_val<T>('c'), 0
		}};
		CHECK(buf == expected_z);
	}

	// Empty string must zero the entire buffer.
	{
		std::array<T, 4> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string(buf, std::string(""));
		const std::array<T, 4> zeros{{0, 0, 0, 0}};
		CHECK(buf == zeros);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z(buf, std::string(""));
		CHECK(buf == zeros);
	}

	// Embedded NUL stops copying at the first NUL and zero-pads the rest (matching strncpy).
	{
		const std::string with_nul("ab\0cd", 5);
		const std::array<T, 8> expected{{
			byte_val<T>('a'), byte_val<T>('b'), 0, 0, 0, 0, 0, 0
		}};

		std::array<T, 8> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string(buf, with_nul);
		CHECK(buf == expected);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z(buf, with_nul);
		CHECK(buf == expected);
	}

	// Leading NUL zeros the entire buffer.
	{
		const std::string leading_nul("\0abc", 4);
		const std::array<T, 4> zeros{{0, 0, 0, 0}};

		std::array<T, 4> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string(buf, leading_nul);
		CHECK(buf == zeros);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z(buf, leading_nul);
		CHECK(buf == zeros);
	}

	// High-bit / non-ASCII bytes preserve exact bit values.
	{
		const std::string utf8("\x80\xc3\xa9\xff", 4);
		std::array<T, 6> buf;
		buf.fill(byte_val<T>(0x55));
		mavlink::set_string(buf, utf8);
		const std::array<T, 6> expected{{
			byte_val<T>(0x80), byte_val<T>(0xc3), byte_val<T>(0xa9), byte_val<T>(0xff),
			0, 0
		}};
		CHECK(buf == expected);

		std::array<T, 4> buf_z;
		buf_z.fill(byte_val<T>(0x55));
		mavlink::set_string_z(buf_z, utf8);
		const std::array<T, 4> expected_z{{
			byte_val<T>(0x80), byte_val<T>(0xc3), byte_val<T>(0xa9), 0
		}};
		CHECK(buf_z == expected_z);
	}

	// Single-element array edge case.
	{
		std::array<T, 1> buf{{byte_val<T>(0x7F)}};
		mavlink::set_string(buf, "abc");
		CHECK(buf[0] == byte_val<T>('a'));

		mavlink::set_string(buf, "");
		CHECK(buf[0] == 0);

		buf[0] = byte_val<T>(0x7F);
		mavlink::set_string_z(buf, "abc");
		CHECK(buf[0] == 0);
	}

	// Zero-length array edge case for set_string.
	{
		std::array<T, 0> empty{};
		mavlink::set_string(empty, "abc");
		CHECK(empty.empty());
	}

	// Explicit template argument <N> and C-string literal conversion.
	{
		std::array<T, 6> buf;
		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string<6>(buf, "hi");
		const std::array<T, 6> expected{{
			byte_val<T>('h'), byte_val<T>('i'), 0, 0, 0, 0
		}};
		CHECK(buf == expected);

		buf.fill(byte_val<T>(0xAA));
		mavlink::set_string_z<6>(buf, "hi");
		CHECK(buf == expected);
	}
}

void test_camera_information()
{
	mavlink::common::msg::CAMERA_INFORMATION msg{};
	msg.vendor_name.fill(0x55);
	msg.model_name.fill(0x55);
	msg.cam_definition_uri.fill('X');

	mavlink::set_string(msg.vendor_name, std::string("Vendor Name"));
	mavlink::set_string_z(msg.model_name, std::string(40, 'M'));
	mavlink::set_string_z(msg.cam_definition_uri, "http://example.com/cam.xml");

	const std::string vendor("Vendor Name");
	for (size_t i = 0; i < msg.vendor_name.size(); ++i) {
		const uint8_t expected = i < vendor.size() ? static_cast<uint8_t>(vendor[i]) : 0;
		CHECK(msg.vendor_name[i] == expected);
	}

	for (size_t i = 0; i + 1 < msg.model_name.size(); ++i) {
		CHECK(msg.model_name[i] == static_cast<uint8_t>('M'));
	}
	CHECK(msg.model_name[msg.model_name.size() - 1] == 0);

	CHECK(mavlink::to_string(msg.cam_definition_uri) == "http://example.com/cam.xml");
	CHECK(msg.cam_definition_uri[msg.cam_definition_uri.size() - 1] == '\0');

	// Verify serialization round-trip preserves the populated string fields.
	mavlink::mavlink_message_t wire{};
	mavlink::MsgMap tx(wire);
	msg.serialize(tx);
	mavlink::mavlink_finalize_message(&wire, 1, 1, msg.MIN_LENGTH, msg.LENGTH, msg.CRC_EXTRA);

	mavlink::MsgMap rx(wire);
	mavlink::common::msg::CAMERA_INFORMATION decoded{};
	decoded.deserialize(rx);

	CHECK(decoded.vendor_name == msg.vendor_name);
	CHECK(decoded.model_name == msg.model_name);
	CHECK(decoded.cam_definition_uri == msg.cam_definition_uri);
}

void test_to_string_unchanged()
{
	const std::array<uint8_t, 3> bytes{{65, 66, 67}};
	CHECK(mavlink::to_string(bytes) == "65, 66, 67");

	const std::array<char, 4> chars{{'A', 'B', 'C', '\0'}};
	CHECK(mavlink::to_string(chars) == "ABC");
}

} // namespace

int main()
{
	test_string_helpers<char>();
	test_string_helpers<uint8_t>();
	test_camera_information();
	test_to_string_unchanged();
	return 0;
}
