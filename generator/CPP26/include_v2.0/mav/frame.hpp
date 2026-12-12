/// @file
/// A frame as its wire bytes, and the header layout.
///
/// MAVLink 2 (the bracketed parts depend on the incompat flags):
///   magic len incompat compat seq sysid[+3] compid msgid*3 [target sysid*4] payload crc*2 [signature*13]
///
/// MAVLink 1, the older form that some radios and old programs still speak:
///   magic len seq sysid compid msgid payload crc*2
///
/// MAVLink 1 has one byte for the message ID and for each system ID, no flags and no
/// signature, and its payload is not cut: it is the message without its extension fields.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "types.hpp"

namespace mav {

/// The start byte of a MAVLink 2 frame.
inline constexpr std::uint8_t magic_v2 = 0xfd;
/// The start byte of a MAVLink 1 frame.
inline constexpr std::uint8_t magic_v1 = 0xfe;

/// The two forms of a frame.
enum class Version : std::uint8_t { v1 = 1, v2 = 2 };

/// @name Incompatibility flags
/// A receiver must drop a frame that has a flag it does not know.
/// @{
inline constexpr std::uint8_t iflag_signed = 0x01;    ///< A signature follows the CRC.
inline constexpr std::uint8_t iflag_sysid32 = 0x02;   ///< The source system ID is 4 bytes.
inline constexpr std::uint8_t iflag_target32 = 0x04;  ///< A 4-byte target system ID follows the message ID.
inline constexpr std::uint8_t iflag_known = 0x07;     ///< All flags this library knows.
/// @}

/// @name Sizes in bytes
/// @{
inline constexpr std::size_t crc_size = 2;            ///< The checksum after the payload.
inline constexpr std::size_t signature_size = 13;     ///< Link ID, 48-bit timestamp, 48-bit hash.
inline constexpr std::size_t max_header_size = 17;    ///< With both wide system IDs; 10 without.
inline constexpr std::size_t header_size_v1 = 6;      ///< The header of a MAVLink 1 frame.
inline constexpr std::size_t max_payload_size = 255;  ///< The length is one byte.
/// The largest frame there can be: 287 bytes. A buffer of this size holds any frame.
inline constexpr std::size_t max_frame_size = max_header_size + max_payload_size + crc_size + signature_size;
/// @}

/// Byte offsets of the header parts that move with the version and the incompat flags.
struct HeaderLayout {
  std::uint8_t sequence;    ///< Frame counter.
  std::uint8_t system;      ///< Source system ID, 1 or 4 bytes.
  std::uint8_t component;   ///< Source component ID.
  std::uint8_t message_id;  ///< Message ID, 3 bytes, or 1 in MAVLink 1.
  std::uint8_t target;      ///< Target system ID, 4 bytes; meaningful only with iflag_target32.
  std::uint8_t payload;     ///< First payload byte; equals the header size.
};

/// The header layout of a MAVLink 2 frame with these incompat flags.
constexpr HeaderLayout header_layout(std::uint8_t incompat_flags) {
  const std::uint8_t component = (incompat_flags & iflag_sysid32) ? 9 : 6;
  const std::uint8_t message_id = component + 1;
  const std::uint8_t target = message_id + 3;
  const std::uint8_t payload = (incompat_flags & iflag_target32) ? target + 4 : target;
  return {4, 5, component, message_id, target, payload};
}

/// The header layout of a MAVLink 1 frame.
inline constexpr HeaderLayout header_layout_v1{2, 3, 4, 5, 6, 6};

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

/// A view of one complete frame. It does not own the bytes, and reading a header field
/// costs a few instructions: nothing is decoded ahead of time.
///
/// FrameView::from() checks the framing only. Whether the frame can be trusted is a separate
/// question with separate answers: mav::crc_ok() for the checksum (it needs the message's
/// CRC_EXTRA) and SigningStreams::verify() for the signature. mav::Parser and mav::Receiver
/// do these checks and deliver the results with the frame.
class FrameView {
 public:
  /// Checks the framing only: magic, known flags and that the size fits the header.
  /// The CRC and the signature are checked separately.
  static constexpr std::optional<FrameView> from(std::span<const std::byte> bytes) {
    if (bytes.size() < 3) {
      return std::nullopt;
    }
    const std::uint8_t magic = static_cast<std::uint8_t>(bytes[0]);
    if (magic != magic_v2 && magic != magic_v1) {
      return std::nullopt;
    }
    const FrameView frame{bytes};
    if ((frame.incompat_flags() & ~iflag_known) != 0 || bytes.size() != frame.expected_size()) {
      return std::nullopt;
    }
    return frame;
  }

  /// The whole frame, from the start byte to the end of the CRC or signature.
  constexpr std::span<const std::byte> bytes() const { return bytes_; }

  /// Which form the frame has.
  constexpr Version version() const { return byte(0) == magic_v1 ? Version::v1 : Version::v2; }

  /// The number of payload bytes sent: in MAVLink 2 after trailing zeros were cut.
  constexpr std::uint8_t payload_size() const { return byte(1); }
  /// The iflag_... bits: what the header and the frame's end look like. None in MAVLink 1.
  constexpr std::uint8_t incompat_flags() const { return version() == Version::v1 ? 0 : byte(2); }

  /// Flags a receiver may ignore. None are defined.
  constexpr std::uint8_t compat_flags() const { return version() == Version::v1 ? 0 : byte(3); }
  /// The sender's frame counter; a gap means frames were lost.
  constexpr std::uint8_t sequence() const { return byte(layout().sequence); }

  /// The system that sent the frame, 8 or 32 bits wide on the wire.
  constexpr SystemId system_id() const {
    return detail::load_le(&bytes_[layout().system], (incompat_flags() & iflag_sysid32) ? 4 : 1);
  }
  /// The component that sent the frame.
  constexpr ComponentId component_id() const { return byte(layout().component); }
  /// Which message the payload is; compare with mav::id_of<M>.
  constexpr MessageId message_id() const {
    return MessageId{detail::load_le(&bytes_[layout().message_id], version() == Version::v1 ? 1 : 3)};
  }

  /// The target system from the extended header, if the frame has one.
  constexpr std::optional<SystemId> header_target() const {
    if (!(incompat_flags() & iflag_target32)) {
      return std::nullopt;
    }
    return detail::load_le(&bytes_[layout().target], 4);
  }

  /// The payload as sent, possibly shorter than the message: see mav::decode().
  constexpr std::span<const std::byte> payload() const { return bytes_.subspan(layout().payload, payload_size()); }

  /// The bytes the CRC covers: everything after the magic up to the end of the payload.
  constexpr std::span<const std::byte> crc_input() const {
    return bytes_.subspan(1, std::size_t{layout().payload} - 1 + payload_size());
  }

  /// The checksum the frame carries.
  constexpr std::uint16_t crc() const {
    return static_cast<std::uint16_t>(detail::load_le(&bytes_[layout().payload + payload_size()], 2));
  }

  /// True if a signature block follows the CRC.
  constexpr bool is_signed() const { return incompat_flags() & iflag_signed; }

  /// The link ID from the signature block. Only for a signed frame.
  constexpr std::uint8_t signature_link_id() const { return byte(bytes_.size() - signature_size); }

  /// The timestamp from the signature block, in units of 10 microseconds since 2015-01-01
  /// UTC. Only for a signed frame.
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
  constexpr HeaderLayout layout() const { return version() == Version::v1 ? header_layout_v1 : header_layout(byte(2)); }

  constexpr std::size_t expected_size() const {
    return layout().payload + payload_size() + crc_size + (is_signed() ? signature_size : 0);
  }

  std::span<const std::byte> bytes_;
};

}  // namespace mav
