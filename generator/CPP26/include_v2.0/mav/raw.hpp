/// @file
/// Frames from payload bytes, for code that has no message struct: a bridge that carries
/// messages in another form, a script, a test.
///
/// There are two ways to make one:
///
/// - mav::encode_raw() takes the payload in wire form and does the rest as mav::encode() does:
///   trailing zeros are cut, the header and CRC are written, the frame is signed if asked.
///   mav::encode_raw_v1() makes a MAVLink 1 frame.
/// - mav::join_frame() takes every part of a frame, checksum and signature included, and puts
///   them together unchanged. That is what a frame that was taken apart elsewhere needs to
///   become bytes again; mav::split_frame() is the way there. Nothing is computed, so a
///   signed frame stays valid.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

#include "codec.hpp"
#include "entry.hpp"
#include "frame.hpp"
#include "signing.hpp"
#include "types.hpp"

namespace mav {

namespace detail {

// Puts `payload` after the header, zero-filled up to `size` bytes, and finishes the frame.
// With `to`, writes the target into the payload first, at the offsets the entry gives.
constexpr std::size_t encode_raw(MessageId id, std::uint8_t crc_extra, std::span<const std::byte> payload,
                                 std::size_t size, Address from, std::uint8_t sequence, std::span<std::byte> out,
                                 SigningLink* signing, const Entry* entry, Address to) {
  const std::uint8_t incompat = incompat_flags_for(from.system, to.system, signing != nullptr);
  const std::size_t header_size = header_layout(incompat).payload;
  if (size > max_payload_size || out.size() < header_size + size + crc_size + (signing ? signature_size : 0)) {
    return 0;
  }
  std::byte* const at = out.data() + header_size;
  std::copy(payload.begin(), payload.end(), at);
  std::fill(at + payload.size(), at + size, std::byte{0});
  if (entry != nullptr) {
    at[entry->target_system_offset] = static_cast<std::byte>(to.system > 255 ? 255 : to.system);
    if (entry->has_target_component) {
      at[entry->target_component_offset] = static_cast<std::byte>(to.component);
    }
  }
  const message info{std::to_underlying(id), crc_extra, 0, static_cast<std::uint8_t>(size)};
  return finish_frame(out, incompat, info, from, sequence, to.system, signing);
}

}  // namespace detail

/// Encodes one frame at the start of `out` from the payload of a message in wire form.
/// `crc_extra` is that of the message. The payload may be cut short or carry extension
/// fields this program does not know: it is sent as it is, less its trailing zeros.
/// Returns the frame size, or 0 if `out` is too small or the payload is over 255 bytes.
constexpr std::size_t encode_raw(MessageId id, std::uint8_t crc_extra, std::span<const std::byte> payload, Address from,
                                 std::uint8_t sequence, std::span<std::byte> out, SigningLink* signing = nullptr) {
  const std::size_t size = std::max<std::size_t>(payload.size(), 1);
  return detail::encode_raw(id, crc_extra, payload, size, from, sequence, out, signing, nullptr, {});
}

/// The same for a message of a table.
constexpr std::size_t encode_raw(const Entry& entry, std::span<const std::byte> payload, Address from,
                                 std::uint8_t sequence, std::span<std::byte> out, SigningLink* signing = nullptr) {
  return encode_raw(entry.id, entry.crc_extra, payload, from, sequence, out, signing);
}

/// The same, addressed to `to` whatever the target bytes of the payload hold. A target system
/// above 255 goes into the extended header, which a payload alone cannot express. Returns 0
/// also if the message has no target system.
constexpr std::size_t encode_raw_to(Address to, const Entry& entry, std::span<const std::byte> payload, Address from,
                                    std::uint8_t sequence, std::span<std::byte> out, SigningLink* signing = nullptr) {
  if (!entry.has_target_system) {
    return 0;
  }
  // Long enough to hold the target bytes, even if the payload was cut before them.
  std::size_t size = std::max<std::size_t>(payload.size(), entry.target_system_offset + std::size_t{1});
  if (entry.has_target_component) {
    size = std::max<std::size_t>(size, entry.target_component_offset + std::size_t{1});
  }
  return detail::encode_raw(entry.id, entry.crc_extra, payload, size, from, sequence, out, signing, &entry, to);
}

namespace detail {

// The MAVLink 1 frame of a payload that is in place after the header, `size` bytes of it.
constexpr std::size_t finish_raw_v1(MessageId id, std::uint8_t crc_extra, std::size_t size, Address from,
                                    std::uint8_t sequence, std::span<std::byte> out) {
  const message info{std::to_underlying(id), crc_extra, static_cast<std::uint8_t>(size),
                     static_cast<std::uint8_t>(size)};
  return finish_frame_v1(out, info, from, sequence);
}

// Puts `payload` after a MAVLink 1 header, cut or zero-filled to `size` bytes.
constexpr void place_v1(std::span<const std::byte> payload, std::size_t size, std::span<std::byte> out) {
  const std::size_t given = std::min(payload.size(), size);
  std::byte* const at = out.data() + header_size_v1;
  std::copy_n(payload.begin(), given, at);
  std::fill(at + given, at + size, std::byte{0});
}

}  // namespace detail

/// Encodes one MAVLink 1 frame at the start of `out` from the payload of a message in wire
/// form. The payload is sent as it is, nothing cut and nothing added: MAVLink 1 expects the
/// message without its extension fields, in full. Returns the frame size, or 0 if `out` is too
/// small, the payload is over 255 bytes, or the message ID or the sender's system ID is.
constexpr std::size_t encode_raw_v1(MessageId id, std::uint8_t crc_extra, std::span<const std::byte> payload,
                                    Address from, std::uint8_t sequence, std::span<std::byte> out) {
  if (std::to_underlying(id) > 255 || from.system > 255 || payload.size() > max_payload_size ||
      out.size() < header_size_v1 + payload.size() + crc_size) {
    return 0;
  }
  detail::place_v1(payload, payload.size(), out);
  return detail::finish_raw_v1(id, crc_extra, payload.size(), from, sequence, out);
}

/// The same for a message of a table, which says how long the message is without its
/// extension fields: a payload that was cut short is filled up with zeros, and extension
/// fields are left out. So the payload of a MAVLink 2 frame can be given as it came.
constexpr std::size_t encode_raw_v1(const Entry& entry, std::span<const std::byte> payload, Address from,
                                    std::uint8_t sequence, std::span<std::byte> out) {
  if (std::to_underlying(entry.id) > 255 || from.system > 255 ||
      out.size() < header_size_v1 + entry.min_len + crc_size) {
    return 0;
  }
  detail::place_v1(payload, entry.min_len, out);
  return detail::finish_raw_v1(entry.id, entry.crc_extra, entry.min_len, from, sequence, out);
}

/// The same, addressed to `to` whatever the target bytes of the payload hold. A target field
/// that is an extension is left out like every extension. Returns 0 also if the message has
/// no target system, or the target system is above 255.
constexpr std::size_t encode_raw_to_v1(Address to, const Entry& entry, std::span<const std::byte> payload, Address from,
                                       std::uint8_t sequence, std::span<std::byte> out) {
  if (!entry.has_target_system || to.system > 255 || std::to_underlying(entry.id) > 255 || from.system > 255 ||
      out.size() < header_size_v1 + entry.min_len + crc_size) {
    return 0;
  }
  detail::place_v1(payload, entry.min_len, out);
  std::byte* const at = out.data() + header_size_v1;
  if (entry.target_system_offset < entry.min_len) {
    at[entry.target_system_offset] = static_cast<std::byte>(to.system);
  }
  if (entry.has_target_component && entry.target_component_offset < entry.min_len) {
    at[entry.target_component_offset] = static_cast<std::byte>(to.component);
  }
  return detail::finish_raw_v1(entry.id, entry.crc_extra, entry.min_len, from, sequence, out);
}

/// A frame taken apart: every value its bytes hold, and nothing derived from them.
struct FrameParts {
  Version version = Version::v2;    ///< MAVLink 1 has no flags, header target or signature, and one-byte IDs.
  std::uint8_t incompat_flags = 0;  ///< The iflag_... bits; they decide which parts below are used.
  std::uint8_t compat_flags = 0;
  std::uint8_t sequence = 0;
  SystemId system = 0;  ///< Above 255 only with iflag_sysid32.
  ComponentId component = 0;
  MessageId id{};
  SystemId header_target = 0;            ///< Used only with iflag_target32.
  std::span<const std::byte> payload;    ///< As sent: up to 255 bytes.
  std::uint16_t crc = 0;                 ///< As sent, right or wrong.
  std::span<const std::byte> signature;  ///< The 13 bytes of the signature block; used only with iflag_signed.
};

/// Takes a frame apart. The spans point into the frame.
constexpr FrameParts split_frame(FrameView frame) {
  FrameParts parts;
  parts.version = frame.version();
  parts.incompat_flags = frame.incompat_flags();
  parts.compat_flags = frame.compat_flags();
  parts.sequence = frame.sequence();
  parts.system = frame.system_id();
  parts.component = frame.component_id();
  parts.id = frame.message_id();
  parts.header_target = frame.header_target().value_or(0);
  parts.payload = frame.payload();
  parts.crc = frame.crc();
  if (frame.is_signed()) {
    parts.signature = frame.bytes().last(signature_size);
  }
  return parts;
}

/// Puts a frame together at the start of `out`, every part unchanged; join_frame() of
/// split_frame() gives the same bytes back. Returns the frame size, or 0 if the parts do not
/// make a frame: a flag this library does not know, a payload over 255 bytes, a system ID
/// that does not fit its field, a signature that is not 13 bytes, or `out` too small; for
/// MAVLink 1 also any flag at all, or a message ID above 255.
constexpr std::size_t join_frame(const FrameParts& parts, std::span<std::byte> out) {
  if (parts.version == Version::v1) {
    const std::size_t end = header_size_v1 + parts.payload.size();
    if (parts.incompat_flags != 0 || parts.compat_flags != 0 || parts.payload.size() > max_payload_size ||
        parts.system > 255 || std::to_underlying(parts.id) > 255 || out.size() < end + crc_size) {
      return 0;
    }
    out[0] = std::byte{magic_v1};
    out[1] = static_cast<std::byte>(parts.payload.size());
    out[header_layout_v1.sequence] = static_cast<std::byte>(parts.sequence);
    out[header_layout_v1.system] = static_cast<std::byte>(parts.system);
    out[header_layout_v1.component] = static_cast<std::byte>(parts.component);
    out[header_layout_v1.message_id] = static_cast<std::byte>(std::to_underlying(parts.id));
    std::copy(parts.payload.begin(), parts.payload.end(), out.begin() + header_size_v1);
    detail::store_le(&out[end], 2, parts.crc);
    return end + crc_size;
  }
  const bool is_signed = parts.incompat_flags & iflag_signed;
  const bool wide_system = parts.incompat_flags & iflag_sysid32;
  const HeaderLayout at = header_layout(parts.incompat_flags);
  const std::size_t end = at.payload + parts.payload.size();
  const std::size_t size = end + crc_size + (is_signed ? signature_size : 0);
  if ((parts.incompat_flags & ~iflag_known) != 0 || parts.payload.size() > max_payload_size ||
      (parts.system > 255 && !wide_system) || std::to_underlying(parts.id) > 0xffffff ||
      (is_signed && parts.signature.size() != signature_size) || out.size() < size) {
    return 0;
  }
  out[0] = std::byte{magic_v2};
  out[1] = static_cast<std::byte>(parts.payload.size());
  out[2] = static_cast<std::byte>(parts.incompat_flags);
  out[3] = static_cast<std::byte>(parts.compat_flags);
  out[4] = static_cast<std::byte>(parts.sequence);
  detail::store_le(&out[5], wide_system ? 4 : 1, parts.system);
  out[at.component] = static_cast<std::byte>(parts.component);
  detail::store_le(&out[at.message_id], 3, std::to_underlying(parts.id));
  if (parts.incompat_flags & iflag_target32) {
    detail::store_le(&out[at.target], 4, parts.header_target);
  }
  std::copy(parts.payload.begin(), parts.payload.end(), out.begin() + at.payload);
  detail::store_le(&out[end], 2, parts.crc);
  if (is_signed) {
    std::copy(parts.signature.begin(), parts.signature.end(), out.subspan(end + crc_size).begin());
  }
  return size;
}

}  // namespace mav
