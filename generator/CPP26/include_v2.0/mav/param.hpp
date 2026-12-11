/// @file
/// Parameter values in PARAM_VALUE and PARAM_SET (and any message with the same two fields).
///
/// These messages carry every value in a float field, with param_type saying what it is. An
/// integer is put there in one of two ways, and the receiver has to know which:
///
///   bytewise  the bytes of the integer in the bytes of the float (PX4;
///             MAV_PROTOCOL_CAPABILITY PARAM_ENCODE_BYTEWISE). This is what the C library's
///             mavlink_param_union_t does.
///   c_cast    the integer converted to float (ArduPilot; PARAM_ENCODE_C_CAST). Integers
///             beyond 24 bits lose their low bits.
///
/// 64-bit integers and doubles do not fit and are not handled here.
#pragma once

#include <bit>
#include <concepts>
#include <cstdint>
#include <limits>
#include <optional>
#include <type_traits>
#include <variant>

#include "reflect.hpp"

namespace mav {

/// How an integer is put into the float. The two ends must agree; a vehicle announces its
/// way in MAV_PROTOCOL_CAPABILITY.
enum class ParamEncoding : std::uint8_t {
  bytewise,  ///< The bytes of the integer in the bytes of the float.
  c_cast,    ///< The integer converted to float.
};

/// The types a parameter can have.
template <class T>
concept ParamType = std::same_as<T, std::uint8_t> || std::same_as<T, std::int8_t> || std::same_as<T, std::uint16_t> ||
                    std::same_as<T, std::int16_t> || std::same_as<T, std::uint32_t> || std::same_as<T, std::int32_t> ||
                    std::same_as<T, float>;

/// A parameter value of any of these types. The order is that of MAV_PARAM_TYPE.
using ParamValue =
    std::variant<std::uint8_t, std::int8_t, std::uint16_t, std::int16_t, std::uint32_t, std::int32_t, float>;

namespace detail {

// The value of MAV_PARAM_TYPE for T: UINT8 = 1 ... INT32 = 6, REAL32 = 9.
template <ParamType T>
inline constexpr unsigned param_type_number =
    std::same_as<T, float> ? 9 : 2 * std::bit_width(sizeof(T)) - (std::is_unsigned_v<T> ? 1 : 0);

}  // namespace detail

/// The float that carries `value`.
template <ParamType T>
constexpr float param_to_float(T value, ParamEncoding encoding) {
  if constexpr (std::same_as<T, float>) {
    return value;
  } else {
    if (encoding == ParamEncoding::c_cast) {
      return static_cast<float>(value);
    }
    // The integer in the low bytes, zeros above, as a zeroed mavlink_param_union_t gives.
    return std::bit_cast<float>(static_cast<std::uint32_t>(static_cast<std::make_unsigned_t<T>>(value)));
  }
}

/// The value of type T that `carried` holds. With c_cast, a float outside the range of T gives
/// the nearest value of T, and not-a-number gives zero.
template <ParamType T>
constexpr T param_from_float(float carried, ParamEncoding encoding) {
  if constexpr (std::same_as<T, float>) {
    return carried;
  } else {
    if (encoding == ParamEncoding::bytewise) {
      return static_cast<T>(std::bit_cast<std::uint32_t>(carried));
    }
    if (carried != carried) {
      return 0;
    }
    // Compared as double: every bound of T is exact there.
    const double wide = carried;
    if (wide <= static_cast<double>(std::numeric_limits<T>::min())) {
      return std::numeric_limits<T>::min();
    }
    if (wide >= static_cast<double>(std::numeric_limits<T>::max())) {
      return std::numeric_limits<T>::max();
    }
    return static_cast<T>(carried);
  }
}

/// A message that carries a parameter value: PARAM_VALUE, PARAM_SET.
template <class M>
concept ParamMessage = Message<M> && requires(M msg) {
  { msg.param_value } -> std::same_as<float&>;
  requires std::is_enum_v<decltype(msg.param_type)>;
};

/// Puts `value` and its type into `msg`.
template <ParamMessage M, ParamType T>
constexpr void set_param(M& msg, T value, ParamEncoding encoding) {
  msg.param_value = param_to_float(value, encoding);
  msg.param_type = static_cast<decltype(msg.param_type)>(detail::param_type_number<T>);
}

/// Puts the value that `value` holds, and its type, into `msg`.
template <ParamMessage M>
constexpr void set_param(M& msg, const ParamValue& value, ParamEncoding encoding) {
  // Not std::visit: it throws for a variant without a value, which cannot happen here.
  template for (constexpr std::size_t i : {0, 1, 2, 3, 4, 5, 6}) {
    if (const auto* held = std::get_if<i>(&value)) {
      set_param(msg, *held, encoding);
    }
  }
}

/// The value in `msg`, as the type that param_type names. Nothing if that type is one that
/// does not fit (64-bit, double) or is not known.
template <ParamMessage M>
constexpr std::optional<ParamValue> get_param(const M& msg, ParamEncoding encoding) {
  const unsigned type = static_cast<unsigned>(msg.param_type);
  template for (constexpr std::size_t i : {0, 1, 2, 3, 4, 5, 6}) {
    using T = std::variant_alternative_t<i, ParamValue>;
    if (type == detail::param_type_number<T>) {
      return ParamValue{std::in_place_index<i>, param_from_float<T>(msg.param_value, encoding)};
    }
  }
  return std::nullopt;
}

}  // namespace mav
