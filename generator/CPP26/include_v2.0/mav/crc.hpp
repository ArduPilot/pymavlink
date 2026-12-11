// CRC-16/MCRF4XX, the MAVLink checksum. Table-free bytewise form, as in the C library.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace mav {

class Crc {
 public:
  constexpr void add(std::uint8_t byte) {
    std::uint8_t tmp = byte ^ static_cast<std::uint8_t>(value_ & 0xff);
    tmp ^= static_cast<std::uint8_t>(tmp << 4);
    value_ = static_cast<std::uint16_t>((value_ >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
  }

  constexpr void add(std::span<const std::byte> bytes) {
    for (std::byte b : bytes) {
      add(static_cast<std::uint8_t>(b));
    }
  }

  constexpr std::uint16_t value() const { return value_; }

 private:
  std::uint16_t value_ = 0xffff;
};

}  // namespace mav
