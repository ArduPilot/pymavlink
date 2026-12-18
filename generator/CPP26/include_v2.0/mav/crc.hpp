/// @file
/// CRC-16/MCRF4XX, the MAVLink checksum.
///
/// A single byte is added with the table-free form of the C library. A run of bytes is added
/// eight at a time with eight tables (4 KiB of constant data), which is four to five times
/// faster; but not where the compiler optimises for size (-Os, -Oz): there the tables would
/// be a large part of a small program, and every byte is added the first way.
/// -DMAV_CRC_TABLES asks for the tables whatever the optimisation, -DMAV_CRC_NO_TABLES for
/// none. A program whose files are built with different optimisation levels should set one
/// of the two, so that all of them agree. Constant evaluation always uses the first way.
#pragma once

#if defined(MAV_CRC_TABLES) && defined(MAV_CRC_NO_TABLES)
#error "MAV_CRC_TABLES and MAV_CRC_NO_TABLES are both defined; choose one."
#endif
#if defined(MAV_CRC_TABLES) || (!defined(MAV_CRC_NO_TABLES) && !defined(__OPTIMIZE_SIZE__))
#define MAV_DETAIL_CRC_TABLES 1
#else
#define MAV_DETAIL_CRC_TABLES 0
#endif

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace mav {

/// A running CRC. Starts at the initial value; add() what the checksum covers, then read
/// value(). For a frame that is everything after the start byte up to the end of the payload,
/// then the CRC_EXTRA of the message.
class Crc {
 public:
  /// True if this build adds runs of bytes with the tables.
  static constexpr bool uses_tables = MAV_DETAIL_CRC_TABLES;

  /// Adds one byte.
  constexpr void add(std::uint8_t byte) {
    std::uint8_t tmp = byte ^ static_cast<std::uint8_t>(value_ & 0xff);
    tmp ^= static_cast<std::uint8_t>(tmp << 4);
    value_ = static_cast<std::uint16_t>((value_ >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
  }

  /// Adds a run of bytes.
  constexpr void add(std::span<const std::byte> bytes) {
#if MAV_DETAIL_CRC_TABLES
    if !consteval {
      bytes = add_by_eight(bytes);
    }
#endif
    for (std::byte b : bytes) {
      add(static_cast<std::uint8_t>(b));
    }
  }

  /// The checksum of what was added so far.
  constexpr std::uint16_t value() const { return value_; }

 private:
#if MAV_DETAIL_CRC_TABLES
  // tables[k][b] is the CRC register after byte b and then k zero bytes went through an
  // all-zero register. The CRC is linear, so eight bytes can be looked up independently and
  // combined with XOR.
  static constexpr std::array<std::array<std::uint16_t, 256>, 8> tables = [] {
    std::array<std::array<std::uint16_t, 256>, 8> t{};
    for (unsigned b = 0; b < 256; ++b) {
      std::uint16_t crc = static_cast<std::uint16_t>(b);
      for (auto& table : t) {
        for (int bit = 0; bit < 8; ++bit) {
          crc = static_cast<std::uint16_t>((crc >> 1) ^ ((crc & 1) ? 0x8408 : 0));
        }
        table[b] = crc;
      }
    }
    return t;
  }();

  // Adds as many whole groups of eight bytes as there are; returns the bytes left over.
  std::span<const std::byte> add_by_eight(std::span<const std::byte> bytes) {
    std::uint16_t crc = value_;
    while (bytes.size() >= 8) {
      std::uint64_t word;
      std::memcpy(&word, bytes.data(), 8);
      if constexpr (std::endian::native == std::endian::big) {
        word = std::byteswap(word);  // the first byte must be the lowest
      }
      word ^= crc;
      crc = static_cast<std::uint16_t>(tables[7][word & 0xff] ^ tables[6][(word >> 8) & 0xff] ^
                                       tables[5][(word >> 16) & 0xff] ^ tables[4][(word >> 24) & 0xff] ^
                                       tables[3][(word >> 32) & 0xff] ^ tables[2][(word >> 40) & 0xff] ^
                                       tables[1][(word >> 48) & 0xff] ^ tables[0][word >> 56]);
      bytes = bytes.subspan(8);
    }
    value_ = crc;
    return bytes;
  }
#endif

  std::uint16_t value_ = 0xffff;
};

}  // namespace mav

#undef MAV_DETAIL_CRC_TABLES
