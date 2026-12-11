// Field types that are not plain scalars.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace mav {

using SystemId = std::uint32_t;
using ComponentId = std::uint8_t;

// A message ID (24 bits on the wire). A type of its own, so that it cannot be mixed up with
// a system ID or any other number: there is no conversion from or to integers except an
// explicit one, MessageId{253} and std::to_underlying(id). For a message type M, use
// mav::id_of<M>.
enum class MessageId : std::uint32_t {};

// A system and one of its components. As a target, zero means "all".
struct Address {
  SystemId system;
  ComponentId component;

  constexpr bool operator==(const Address&) const = default;
};

// A char[N] field. On the wire a string shorter than N is NUL-terminated and a string of
// exactly N characters has no terminator. Some fields are documented as always terminated;
// the XML does not say which, so the caller picks the setter.
template <std::size_t N>
struct chars {
  std::array<char, N> data;

  // The text up to the first NUL, or all N characters.
  constexpr std::string_view view() const {
    std::size_t n = 0;
    while (n < N && data[n] != '\0') {
      ++n;
    }
    return {data.data(), n};
  }

  // Copies up to N characters and zero-fills the rest. Returns false if `s` was cut.
  constexpr bool set(std::string_view s) { return assign(s, N); }

  // Copies up to N-1 characters, so the field always ends with a NUL.
  constexpr bool set_z(std::string_view s) { return assign(s, N - 1); }

  constexpr bool operator==(const chars&) const = default;

 private:
  constexpr bool assign(std::string_view s, std::size_t capacity) {
    const std::size_t n = s.size() < capacity ? s.size() : capacity;
    for (std::size_t i = 0; i < n; ++i) {
      data[i] = s[i];
    }
    for (std::size_t i = n; i < N; ++i) {
      data[i] = '\0';
    }
    return n == s.size();
  }
};

}  // namespace mav
