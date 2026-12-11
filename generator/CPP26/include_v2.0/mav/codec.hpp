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

#include "address.hpp"
#include "crc.hpp"
#include "frame.hpp"
#include "reflect.hpp"
#include "signing.hpp"
#include "types.hpp"

namespace mav {

// The wire is little-endian. On a little-endian host fields are copied as they are; on a
// big-endian host each one is byte-swapped on the way. Mixed-endian hosts are not supported.
static_assert(std::endian::native == std::endian::little || std::endian::native == std::endian::big);

namespace detail {

template <class T>
concept Scalar = std::is_arithmetic_v<T> || std::is_enum_v<T>;

template <std::size_t Size>
struct uint_of_size;
template <>
struct uint_of_size<2> {
  using type = std::uint16_t;
};
template <>
struct uint_of_size<4> {
  using type = std::uint32_t;
};
template <>
struct uint_of_size<8> {
  using type = std::uint64_t;
};

// Converts a field between host and wire byte order; the same operation in both directions.
template <Scalar T>
constexpr T swap_if_big_endian(T value) {
  if constexpr (std::endian::native == std::endian::little || sizeof(T) == 1) {
    return value;
  } else {
    using Bits = typename uint_of_size<sizeof(T)>::type;
    return std::bit_cast<T>(std::byteswap(std::bit_cast<Bits>(value)));
  }
}

template <Scalar T>
constexpr void put(std::byte* out, T value) {
  value = swap_if_big_endian(value);
  if consteval {
    const auto raw = std::bit_cast<std::array<std::byte, sizeof(T)>>(value);
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      out[i] = raw[i];
    }
  } else {
    std::memcpy(out, &value, sizeof(T));  // a plain store; `out` need not be aligned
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
  if consteval {
    std::array<std::byte, sizeof(T)> raw{};
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      raw[i] = in[i];
    }
    value = std::bit_cast<T>(raw);
  } else {
    std::memcpy(&value, in, sizeof(T));  // a plain load; `in` need not be aligned
  }
  value = swap_if_big_endian(value);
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

// The buffer size that is always enough for encode() of M, signed or not.
template <Message M>
inline constexpr std::size_t max_encoded_size = max_header_size + message_info<M>.max_len + crc_size + signature_size;

namespace detail {

constexpr std::uint8_t incompat_flags_for(SystemId source, SystemId target, bool is_signed) {
  return static_cast<std::uint8_t>((source > 255 ? iflag_sysid32 : 0) | (target > 255 ? iflag_target32 : 0) |
                                   (is_signed ? iflag_signed : 0));
}

// The part of encode() that is the same for every message, kept out of the template so that
// it exists once (hence noinline: at -O2 the compiler would copy it into every message's
// encoder). Expects the untrimmed payload already in place after the header. Signs the frame
// if `signing` is given. Returns the frame size.
[[gnu::noinline]] constexpr std::size_t finish_frame(std::span<std::byte> out, std::uint8_t incompat,
                                                     const message& info, Address from, std::uint8_t sequence,
                                                     SystemId target, SigningLink* signing) {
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
  if (signing == nullptr) {
    return end + crc_size;
  }
  append_signature(out, end + crc_size, *signing);
  return end + crc_size + signature_size;
}

// Copies a payload that was sent short to `out` and fills the rest of `out` with zeros.
// The same for every message, hence kept out of line.
[[gnu::noinline]] constexpr void pad_payload(std::span<const std::byte> sent, std::span<std::byte> out) {
  if consteval {
    for (std::size_t i = 0; i < out.size(); ++i) {
      out[i] = i < sent.size() ? sent[i] : std::byte{0};
    }
  } else {
    std::memcpy(out.data(), sent.data(), sent.size());
    std::memset(out.data() + sent.size(), 0, out.size() - sent.size());
  }
}

}  // namespace detail

// Encodes `msg` as one frame at the start of `out`, signed if `signing` is given.
// Returns the frame size, or 0 if `out` is too small (max_encoded_size<M> always fits).
template <Message M>
constexpr std::size_t encode(const M& msg, Address from, std::uint8_t sequence, std::span<std::byte> out,
                             SigningLink* signing = nullptr) {
  SystemId target = 0;
  if constexpr (Targeted<M>) {
    target = mav::target(msg).system;
  }
  const std::uint8_t incompat = detail::incompat_flags_for(from.system, target, signing != nullptr);
  const std::size_t header_size = header_layout(incompat).payload;
  if (out.size() < header_size + message_info<M>.max_len + crc_size + (signing ? signature_size : 0)) {
    return 0;
  }
  encode_payload(msg, out.data() + header_size);
  return detail::finish_frame(out, incompat, message_info<M>, from, sequence, target, signing);
}

// The same, but addressed to `to` whatever the target fields of `msg` hold. `msg` is neither
// changed nor copied.
template <Targeted M>
constexpr std::size_t encode_to(Address to, const M& msg, Address from, std::uint8_t sequence, std::span<std::byte> out,
                                SigningLink* signing = nullptr) {
  const std::uint8_t incompat = detail::incompat_flags_for(from.system, to.system, signing != nullptr);
  const std::size_t header_size = header_layout(incompat).payload;
  if (out.size() < header_size + message_info<M>.max_len + crc_size + (signing ? signature_size : 0)) {
    return 0;
  }
  std::byte* payload = out.data() + header_size;
  encode_payload(msg, payload);
  constexpr std::size_t system_at = detail::annotation<wire>(detail::field_with<target_system_t>(^^M)).offset;
  payload[system_at] = static_cast<std::byte>(to.system > 255 ? 255 : to.system);
  if constexpr (ComponentTargeted<M>) {
    constexpr std::size_t component_at = detail::annotation<wire>(detail::field_with<target_component_t>(^^M)).offset;
    payload[component_at] = static_cast<std::byte>(to.component);
  }
  return detail::finish_frame(out, incompat, message_info<M>, from, sequence, to.system, signing);
}

// The sending side of one link: who we are, the sequence counter and, if frames are to be
// signed, the signing state. Each frame encoded takes the next sequence number.
class Sender {
 public:
  constexpr explicit Sender(Address self, SigningLink* signing = nullptr) : self_(self), signing_(signing) {}

  template <Message M>
  constexpr std::size_t encode(const M& msg, std::span<std::byte> out) {
    return sent(mav::encode(msg, self_, sequence_, out, signing_));
  }

  // Addressed to `to`, whatever the target fields of `msg` hold. Does not compile for a
  // message without a target.
  template <Targeted M>
  constexpr std::size_t encode_to(Address to, const M& msg, std::span<std::byte> out) {
    return sent(mav::encode_to(to, msg, self_, sequence_, out, signing_));
  }

  constexpr Address self() const { return self_; }
  constexpr std::uint8_t next_sequence() const { return sequence_; }

 private:
  constexpr std::size_t sent(std::size_t size) {
    sequence_ += size != 0;
    return size;
  }

  Address self_;
  SigningLink* signing_;
  std::uint8_t sequence_ = 0;
};

// True if the frame's CRC is right for a message with this CRC_EXTRA.
constexpr bool crc_ok(FrameView frame, std::uint8_t crc_extra) {
  Crc crc;
  crc.add(frame.crc_input());
  crc.add(crc_extra);
  return crc.value() == frame.crc();
}

// Decodes the payload of `frame` into `msg`. Returns false, leaving `msg` alone, if the
// frame carries another message. Missing trailing bytes read as zero; bytes beyond what M
// knows (a newer sender's extensions) are ignored. The CRC is not checked here.
template <Message M>
[[nodiscard]] constexpr bool decode(FrameView frame, M& msg) {
  if (frame.message_id() != id_of<M>) {
    return false;
  }
  // Read straight from the frame when all of the payload is there; otherwise from a
  // zero-padded copy.
  std::span<const std::byte> sent = frame.payload();
  std::array<std::byte, message_info<M>.max_len> padded;
  const std::byte* payload = sent.data();
  if (sent.size() < message_info<M>.max_len) {
    detail::pad_payload(sent, padded);
    payload = padded.data();
  }

  template for (constexpr std::meta::info field : detail::fields(^^M)) {
    constexpr std::size_t at = detail::annotation<wire>(field).offset;
    if constexpr (detail::has_annotation<target_system_t>(field)) {
      // The header target, when present, overrides the payload byte.
      msg.[:field:] = frame.header_target().value_or(static_cast<std::uint8_t>(payload[at]));
    } else {
      detail::get(payload + at, msg.[:field:]);
    }
  }
  return true;
}

enum class DecodeError : std::uint8_t {
  wrong_message_id,
};

// The same, returning the message. Convenient; the form above avoids a copy of the struct.
template <Message M>
constexpr std::expected<M, DecodeError> decode(FrameView frame) {
  M msg{};
  if (!decode(frame, msg)) {
    return std::unexpected(DecodeError::wrong_message_id);
  }
  return msg;
}

}  // namespace mav
