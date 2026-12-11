// Encode a message struct into a frame and decode a frame into a message struct.
#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <optional>
#include <span>
#include <type_traits>

#include "crc.hpp"
#include "frame.hpp"
#include "reflect.hpp"
#include "types.hpp"

namespace mav {

// Fields are copied byte for byte, so the host must store them as the wire does.
static_assert(std::endian::native == std::endian::little, "a little-endian target is required");

namespace detail {

template <class T>
concept Scalar = std::is_arithmetic_v<T> || std::is_enum_v<T>;

template <Scalar T>
constexpr void put(std::byte* out, T value) {
  const auto raw = std::bit_cast<std::array<std::byte, sizeof(T)>>(value);
  for (std::size_t i = 0; i < sizeof(T); ++i) {
    out[i] = raw[i];
  }
}

template <Scalar T, std::size_t N>
constexpr void put(std::byte* out, const std::array<T, N>& values) {
  for (std::size_t i = 0; i < N; ++i) {
    put(out + i * sizeof(T), values[i]);
  }
}

template <std::size_t N>
constexpr void put(std::byte* out, const chars<N>& text) {
  for (std::size_t i = 0; i < N; ++i) {
    out[i] = static_cast<std::byte>(static_cast<unsigned char>(text.data[i]));
  }
}

template <Scalar T>
constexpr void get(const std::byte* in, T& value) {
  std::array<std::byte, sizeof(T)> raw{};
  for (std::size_t i = 0; i < sizeof(T); ++i) {
    raw[i] = in[i];
  }
  value = std::bit_cast<T>(raw);
}

template <Scalar T, std::size_t N>
constexpr void get(const std::byte* in, std::array<T, N>& values) {
  for (std::size_t i = 0; i < N; ++i) {
    get(in + i * sizeof(T), values[i]);
  }
}

template <std::size_t N>
constexpr void get(const std::byte* in, chars<N>& text) {
  for (std::size_t i = 0; i < N; ++i) {
    text.data[i] = static_cast<char>(static_cast<unsigned char>(in[i]));
  }
}

}  // namespace detail

// The target system of a message, or nothing if the message has no such field.
template <Message M>
constexpr std::optional<SystemId> target_system_of(const M& msg) {
  template for (constexpr std::meta::info field : detail::fields(^^M)) {
    if constexpr (detail::has_annotation<target_system_t>(field)) {
      return msg.[:field:];
    }
  }
  return std::nullopt;
}

// Writes all max_len payload bytes of `msg` to `out`, untrimmed.
template <Message M>
constexpr void encode_payload(const M& msg, std::byte* out) {
  template for (constexpr std::meta::info field : detail::fields(^^M)) {
    constexpr std::size_t at = detail::annotation<wire>(field).offset;
    if constexpr (detail::has_annotation<target_system_t>(field)) {
      // A wide target goes into the header; the payload byte then holds 255.
      const SystemId id = msg.[:field:];
      out[at] = static_cast<std::byte>(id > 255 ? 255 : id);
    } else {
      detail::put(out + at, msg.[:field:]);
    }
  }
}

// Who sends the frame.
struct Sender {
  SystemId system;
  ComponentId component;
};

// The buffer size that is always enough for encode() of M (unsigned).
template <Message M>
inline constexpr std::size_t max_encoded_size = max_header_size + message_info<M>.max_len + crc_size;

namespace detail {

constexpr std::uint8_t incompat_flags_for(SystemId source, SystemId target) {
  return static_cast<std::uint8_t>((source > 255 ? iflag_sysid32 : 0) | (target > 255 ? iflag_target32 : 0));
}

// The part of encode() that is the same for every message, kept out of the template so that
// it exists once. Expects the untrimmed payload already in place after the header.
// Returns the frame size.
constexpr std::size_t finish_frame(std::span<std::byte> out, std::uint8_t incompat, const message& info, Sender from,
                                   std::uint8_t sequence, SystemId target) {
  const HeaderLayout at = header_layout(incompat);
  // Trailing zero bytes are not sent, but at least one payload byte is.
  std::size_t size = info.max_len;
  while (size > 1 && out[at.payload + size - 1] == std::byte{0}) {
    --size;
  }

  out[0] = std::byte{magic_v2};
  out[1] = static_cast<std::byte>(size);
  out[2] = static_cast<std::byte>(incompat);
  out[3] = std::byte{0};
  out[4] = static_cast<std::byte>(sequence);
  store_le(&out[5], (incompat & iflag_sysid32) ? 4 : 1, from.system);
  out[at.component] = static_cast<std::byte>(from.component);
  store_le(&out[at.message_id], 3, info.id);
  if (incompat & iflag_target32) {
    store_le(&out[at.target], 4, target);
  }

  const std::size_t end = at.payload + size;
  Crc crc;
  crc.add(out.subspan(1, end - 1));
  crc.add(info.crc_extra);
  store_le(&out[end], 2, crc.value());
  return end + crc_size;
}

// Copies the payload of `frame` to `out`, cutting it or padding it with zeros to out.size().
constexpr void load_payload(FrameView frame, std::span<std::byte> out) {
  const std::span<const std::byte> sent = frame.payload();
  const std::size_t n = sent.size() < out.size() ? sent.size() : out.size();
  if consteval {
    for (std::size_t i = 0; i < n; ++i) {
      out[i] = sent[i];
    }
    for (std::size_t i = n; i < out.size(); ++i) {
      out[i] = std::byte{0};
    }
  } else {
    std::memcpy(out.data(), sent.data(), n);
    std::memset(out.data() + n, 0, out.size() - n);
  }
}

}  // namespace detail

// Encodes `msg` as one unsigned frame at the start of `out`.
// Returns the frame size, or 0 if `out` is too small.
template <Message M>
constexpr std::size_t encode(const M& msg, Sender from, std::uint8_t sequence, std::span<std::byte> out) {
  const SystemId target = target_system_of(msg).value_or(0);
  const std::uint8_t incompat = detail::incompat_flags_for(from.system, target);
  const std::size_t header_size = header_layout(incompat).payload;
  if (out.size() < header_size + message_info<M>.max_len + crc_size) {
    return 0;
  }
  encode_payload(msg, out.data() + header_size);
  return detail::finish_frame(out, incompat, message_info<M>, from, sequence, target);
}

// True if the frame's CRC is right for a message with this CRC_EXTRA.
constexpr bool crc_ok(FrameView frame, std::uint8_t crc_extra) {
  Crc crc;
  crc.add(frame.crc_input());
  crc.add(crc_extra);
  return crc.value() == frame.crc();
}

enum class DecodeError : std::uint8_t {
  wrong_message_id,
};

// Decodes the payload of `frame` as M. Missing trailing bytes read as zero; bytes beyond
// what M knows (a newer sender's extensions) are ignored. The CRC is not checked here.
template <Message M>
constexpr std::expected<M, DecodeError> decode(FrameView frame) {
  constexpr message info = message_info<M>;
  if (frame.message_id() != info.id) {
    return std::unexpected(DecodeError::wrong_message_id);
  }

  std::array<std::byte, info.max_len> payload;
  detail::load_payload(frame, payload);

  M msg{};
  template for (constexpr std::meta::info field : detail::fields(^^M)) {
    constexpr std::size_t at = detail::annotation<wire>(field).offset;
    if constexpr (detail::has_annotation<target_system_t>(field)) {
      // The header target, when present, overrides the payload byte.
      msg.[:field:] = frame.header_target().value_or(static_cast<std::uint8_t>(payload[at]));
    } else {
      detail::get(payload.data() + at, msg.[:field:]);
    }
  }
  return msg;
}

}  // namespace mav
