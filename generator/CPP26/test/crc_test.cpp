// The CRC that runs (eight bytes at a time, see crc.hpp) against the bytewise form that the
// compiler evaluates: every length from 0 to 300 bytes, at every start within a word, added
// in one piece and in two.
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

#include "mav/crc.hpp"

namespace {

constexpr std::size_t max_length = 300;
constexpr std::size_t starts = 8;

constexpr std::array<std::byte, max_length + starts> make_data() {
  std::array<std::byte, max_length + starts> data{};
  std::uint32_t state = 12345;
  for (std::byte& b : data) {
    state = state * 1664525u + 1013904223u;
    b = static_cast<std::byte>(state >> 24);
  }
  return data;
}
constexpr auto data = make_data();

// The CRC of data[start, start + length), added as two pieces split at `split`.
constexpr std::uint16_t crc_of(std::size_t start, std::size_t length, std::size_t split) {
  const std::span<const std::byte> piece = std::span<const std::byte>(data).subspan(start, length);
  mav::Crc crc;
  crc.add(piece.first(split));
  crc.add(piece.subspan(split));
  return crc.value();
}

constexpr auto make_expected() {
  std::array<std::array<std::uint16_t, max_length + 1>, starts> expected{};
  for (std::size_t start = 0; start < starts; ++start) {
    for (std::size_t length = 0; length <= max_length; ++length) {
      expected[start][length] = crc_of(start, length, 0);
    }
  }
  return expected;
}
constexpr auto expected = make_expected();  // computed by the compiler, bytewise

// The check value of CRC-16/MCRF4XX from the catalogue of CRC algorithms: "123456789".
constexpr std::uint16_t check_value() {
  mav::Crc crc;
  for (char c : {'1', '2', '3', '4', '5', '6', '7', '8', '9'}) {
    crc.add(static_cast<std::uint8_t>(c));
  }
  return crc.value();
}
static_assert(check_value() == 0x6f91);

}  // namespace

int main() {
  int failures = 0;
  for (std::size_t start = 0; start < starts; ++start) {
    for (std::size_t length = 0; length <= max_length; ++length) {
      failures += crc_of(start, length, 0) != expected[start][length];
      failures += crc_of(start, length, length / 3) != expected[start][length];
    }
  }
  const std::array<std::byte, 9> digits{std::byte{'1'}, std::byte{'2'}, std::byte{'3'}, std::byte{'4'}, std::byte{'5'},
                                        std::byte{'6'}, std::byte{'7'}, std::byte{'8'}, std::byte{'9'}};
  mav::Crc crc;
  crc.add(digits);
  failures += crc.value() != 0x6f91;
#if defined(MAV_CRC_NO_TABLES)
  const char* const kind = "bytewise";
#else
  const char* const kind = "eight tables";
#endif
  std::printf("crc (%s): lengths 0 to 300 at 8 starts, whole and split; %d failures\n", kind, failures);
  return failures != 0;
}
