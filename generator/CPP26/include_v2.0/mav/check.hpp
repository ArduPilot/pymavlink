/// @file
/// Cross-checks for tests: derive the wire layout and CRC_EXTRA of a message from its struct
/// alone and compare them with the values the generator wrote into the annotations.
/// Not needed to use the library.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <meta>
#include <string_view>
#include <type_traits>
#include <vector>

#include "crc.hpp"
#include "reflect.hpp"
#include "types.hpp"

namespace mav::check {

/// One field of a message, as reflection sees it.
struct Field {
  std::string_view name;     ///< As in the XML.
  std::string_view type;     ///< MAVLink name of the element type, such as "uint16_t".
  std::size_t element_size;  ///< Size of one element on the wire.
  std::size_t count;         ///< Array length, 0 for a scalar.
  bool is_extension;         ///< Declared after `<extensions/>`.
  std::size_t offset;        ///< Payload offset, as annotated.

  /// Bytes the field takes in the payload.
  constexpr std::size_t size() const { return element_size * (count ? count : 1); }
};

namespace detail {

template <class T>
struct shape {
  using element = T;
  static constexpr std::size_t count = 0;
};
template <class T, std::size_t N>
struct shape<std::array<T, N>> {
  using element = T;
  static constexpr std::size_t count = N;
};
template <std::size_t N>
struct shape<chars<N>> {
  using element = char;
  static constexpr std::size_t count = N;
};

template <class T>
struct wire_scalar {
  using type = T;
};
template <class T>
  requires std::is_enum_v<T>
struct wire_scalar<T> {
  using type = std::underlying_type_t<T>;
};

// The MAVLink name of a field element type. Any other type does not compile.
template <class T>
extern const std::string_view type_name;
template <>
inline constexpr std::string_view type_name<char> = "char";
template <>
inline constexpr std::string_view type_name<std::uint8_t> = "uint8_t";
template <>
inline constexpr std::string_view type_name<std::int8_t> = "int8_t";
template <>
inline constexpr std::string_view type_name<std::uint16_t> = "uint16_t";
template <>
inline constexpr std::string_view type_name<std::int16_t> = "int16_t";
template <>
inline constexpr std::string_view type_name<std::uint32_t> = "uint32_t";
template <>
inline constexpr std::string_view type_name<std::int32_t> = "int32_t";
template <>
inline constexpr std::string_view type_name<std::uint64_t> = "uint64_t";
template <>
inline constexpr std::string_view type_name<std::int64_t> = "int64_t";
template <>
inline constexpr std::string_view type_name<float> = "float";
template <>
inline constexpr std::string_view type_name<double> = "double";

}  // namespace detail

/// The fields of M in XML order.
template <Message M>
consteval std::vector<Field> fields() {
  std::vector<Field> result;
  template for (constexpr std::meta::info field : mav::detail::fields(^^M)) {
    using T = typename[:std::meta::type_of(field):];
    Field f{};
    f.name = std::meta::identifier_of(field);
    f.is_extension = mav::detail::has_annotation<extension_t>(field);
    f.offset = mav::detail::annotation<wire>(field).offset;
    if (mav::detail::has_annotation<target_system_t>(field)) {
      f.type = "uint8_t";  // 32 bits in the struct, one byte in the payload
      f.element_size = 1;
    } else {
      using Element = typename detail::wire_scalar<typename detail::shape<T>::element>::type;
      f.type = detail::type_name<Element>;
      f.element_size = sizeof(Element);
      f.count = detail::shape<T>::count;
    }
    result.push_back(f);
  }
  return result;
}

/// The fields of M in wire order: base fields by element size, largest first, keeping the XML
/// order among equals; then the extension fields in XML order.
template <Message M>
consteval std::vector<Field> wire_order() {
  std::vector<Field> base;
  std::vector<Field> extensions;
  for (const Field& f : fields<M>()) {
    (f.is_extension ? extensions : base).push_back(f);
  }
  for (std::size_t i = 1; i < base.size(); ++i) {  // stable insertion sort
    for (std::size_t j = i; j > 0 && base[j - 1].element_size < base[j].element_size; --j) {
      std::swap(base[j - 1], base[j]);
    }
  }
  base.insert(base.end(), extensions.begin(), extensions.end());
  return base;
}

/// True if every annotated offset and both lengths agree with the derived layout.
template <Message M>
consteval bool layout_matches() {
  std::size_t offset = 0;
  std::size_t min_len = 0;
  for (const Field& f : wire_order<M>()) {
    if (f.offset != offset) {
      return false;
    }
    offset += f.size();
    if (!f.is_extension) {
      min_len = offset;
    }
  }
  return min_len == message_info<M>.min_len && offset == message_info<M>.max_len;
}

/// CRC_EXTRA derived from the message name and its base fields, as mavparse.message_checksum().
template <Message M>
consteval std::uint8_t crc_extra() {
  Crc crc;
  const auto add = [&crc](std::string_view text) {
    for (char c : text) {
      crc.add(static_cast<std::uint8_t>(c));
    }
    crc.add(' ');
  };
  add(std::meta::identifier_of(^^M));
  for (const Field& f : wire_order<M>()) {
    if (f.is_extension) {
      break;
    }
    add(f.type);
    add(f.name);
    if (f.count) {
      crc.add(static_cast<std::uint8_t>(f.count));
    }
  }
  return static_cast<std::uint8_t>((crc.value() & 0xff) ^ (crc.value() >> 8));
}

/// Field-by-field equality of two messages.
template <Message M>
constexpr bool equal(const M& a, const M& b) {
  template for (constexpr std::meta::info field : mav::detail::fields(^^M)) {
    if (!(a.[:field:] == b.[:field:])) {
      return false;
    }
  }
  return true;
}

}  // namespace mav::check
