/// @file
/// Frames from payload bytes, for code that has no message struct: a bridge that carries
/// messages in another form, a script, a test.
///
/// There are two ways to make one:
///
/// - mav::encode_raw() takes the payload in wire form and does the rest as mav::encode() does:
///   trailing zeros are cut, the header and CRC are written, the frame is signed if asked.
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

/// A frame taken apart: every value its bytes hold, and nothing derived from them.
struct FrameParts {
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
/// that does not fit its field, a signature that is not 13 bytes, or `out` too small.
constexpr std::size_t join_frame(const FrameParts& parts, std::span<std::byte> out) {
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
    std::copy(parts.signature.begin(), parts.signature.end(), out.begin() + end + crc_size);
  }
  return size;
}

}  // namespace mav
