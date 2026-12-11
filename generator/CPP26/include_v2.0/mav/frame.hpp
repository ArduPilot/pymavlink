// A MAVLink 2 frame as its wire bytes, and the header layout.
//
// Layout (the bracketed parts depend on the incompat flags):
//   magic len incompat compat seq sysid[+3] compid msgid*3 [target sysid*4] payload crc*2 [signature*13]
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "types.hpp"

namespace mav {

inline constexpr std::uint8_t magic_v2 = 0xfd;

inline constexpr std::uint8_t iflag_signed = 0x01;    // a signature follows the CRC
inline constexpr std::uint8_t iflag_sysid32 = 0x02;   // source system ID is 4 bytes
inline constexpr std::uint8_t iflag_target32 = 0x04;  // a 4-byte target system ID follows the message ID
inline constexpr std::uint8_t iflag_known = 0x07;

inline constexpr std::size_t crc_size = 2;
inline constexpr std::size_t signature_size = 13;
inline constexpr std::size_t max_header_size = 17;
inline constexpr std::size_t max_payload_size = 255;
inline constexpr std::size_t max_frame_size = max_header_size + max_payload_size + crc_size + signature_size;

// Byte offsets of the header parts that move with the incompat flags.
struct HeaderLayout {
  std::uint8_t component;
  std::uint8_t message_id;
  std::uint8_t target;   // meaningful only with iflag_target32
  std::uint8_t payload;  // equals the header size
};

constexpr HeaderLayout header_layout(std::uint8_t incompat_flags) {
  const std::uint8_t component = (incompat_flags & iflag_sysid32) ? 9 : 6;
  const std::uint8_t message_id = component + 1;
  const std::uint8_t target = message_id + 3;
  const std::uint8_t payload = (incompat_flags & iflag_target32) ? target + 4 : target;
  return {component, message_id, target, payload};
}

namespace detail {

constexpr std::uint32_t load_le(const std::byte* p, std::size_t n) {
  std::uint32_t v = 0;
  for (std::size_t i = 0; i < n; ++i) {
    v |= static_cast<std::uint32_t>(p[i]) << (8 * i);
  }
  return v;
}

constexpr void store_le(std::byte* p, std::size_t n, std::uint32_t v) {
  for (std::size_t i = 0; i < n; ++i) {
    p[i] = static_cast<std::byte>(v >> (8 * i));
  }
}

}  // namespace detail

// A view of one complete frame. It does not own the bytes.
class FrameView {
 public:
  // Checks the framing only: magic, known flags and that the size fits the header.
  // The CRC and the signature are checked separately.
  static constexpr std::optional<FrameView> from(std::span<const std::byte> bytes) {
    if (bytes.size() < 3 || static_cast<std::uint8_t>(bytes[0]) != magic_v2) {
      return std::nullopt;
    }
    const FrameView frame{bytes};
    if ((frame.incompat_flags() & ~iflag_known) != 0 || bytes.size() != frame.expected_size()) {
      return std::nullopt;
    }
    return frame;
  }

  constexpr std::span<const std::byte> bytes() const { return bytes_; }

  constexpr std::uint8_t payload_size() const { return byte(1); }
  constexpr std::uint8_t incompat_flags() const { return byte(2); }
  constexpr std::uint8_t compat_flags() const { return byte(3); }
  constexpr std::uint8_t sequence() const { return byte(4); }

  constexpr SystemId system_id() const {
    return detail::load_le(&bytes_[5], (incompat_flags() & iflag_sysid32) ? 4 : 1);
  }
  constexpr ComponentId component_id() const { return byte(layout().component); }
  constexpr MessageId message_id() const { return MessageId{detail::load_le(&bytes_[layout().message_id], 3)}; }

  // The target system from the extended header, if the frame has one.
  constexpr std::optional<SystemId> header_target() const {
    if (!(incompat_flags() & iflag_target32)) {
      return std::nullopt;
    }
    return detail::load_le(&bytes_[layout().target], 4);
  }

  constexpr std::span<const std::byte> payload() const {
    return bytes_.subspan(layout().payload, payload_size());
  }

  // The bytes the CRC covers: everything after the magic up to the end of the payload.
  constexpr std::span<const std::byte> crc_input() const {
    return bytes_.subspan(1, layout().payload - 1 + payload_size());
  }

  constexpr std::uint16_t crc() const {
    return static_cast<std::uint16_t>(detail::load_le(&bytes_[layout().payload + payload_size()], 2));
  }

  constexpr bool is_signed() const { return incompat_flags() & iflag_signed; }

  // The two fields of the signature block that are sent in clear. Only for a signed frame.
  constexpr std::uint8_t signature_link_id() const { return byte(bytes_.size() - signature_size); }
  constexpr std::uint64_t signature_timestamp() const {
    std::uint64_t timestamp = 0;
    for (std::size_t i = 0; i < 6; ++i) {
      timestamp |= static_cast<std::uint64_t>(byte(bytes_.size() - signature_size + 1 + i)) << (8 * i);
    }
    return timestamp;
  }

 private:
  constexpr explicit FrameView(std::span<const std::byte> bytes) : bytes_(bytes) {}

  constexpr std::uint8_t byte(std::size_t at) const { return static_cast<std::uint8_t>(bytes_[at]); }
  constexpr HeaderLayout layout() const { return header_layout(incompat_flags()); }

  constexpr std::size_t expected_size() const {
    return layout().payload + payload_size() + crc_size + (is_signed() ? signature_size : 0);
  }

  std::span<const std::byte> bytes_;
};

}  // namespace mav
