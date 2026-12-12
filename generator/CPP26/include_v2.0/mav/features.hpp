/// @file
/// Compile-time questions about what a dialect has, asked by name. For code that must build
/// against older and newer message definitions:
///
///   if (mav::has_field<TIMESYNC, "target_system">) ...
///   mav::set<"target_system">(msg, 5);            // does nothing and returns false if absent
///   auto id = mav::get_or<"target_system">(msg, 0);
///   auto type = mav::enumerator_or<MAV_TYPE, "SPACESHIP">(MAV_TYPE::GENERIC);
///
/// A name that does not exist is not an error here, so a misspelt name is not caught either.
/// Code that names a missing *type* cannot be saved this way; for that the generator writes
/// MAVLINK_HAS_... macros (`<dialect>_features.hpp`) to use with `#if`.
#pragma once

#include <algorithm>
#include <cstddef>
#include <meta>
#include <string_view>
#include <type_traits>

#include "annotations.hpp"
#include "reflect.hpp"

namespace mav {

/// A name given as a template argument: mav::has_field<M, "name">.
template <std::size_t N>
struct Name {
  char text[N]{};  ///< The characters and the terminating NUL.

  /// From a string literal; that is what makes mav::has_field<M, "name"> work.
  consteval Name(const char (&literal)[N]) { std::copy_n(literal, N, text); }

  /// The name without the terminating NUL.
  constexpr std::string_view view() const { return {text, N - 1}; }
};

namespace detail {

// The field of a message struct with this name, or a null reflection.
consteval std::meta::info field_named(std::meta::info type, std::string_view name) {
  for (std::meta::info field : fields(type)) {
    if (std::meta::identifier_of(field) == name) {
      return field;
    }
  }
  return {};
}

consteval std::meta::info enumerator_named(std::meta::info type, std::string_view name) {
  for (std::meta::info enumerator : std::meta::enumerators_of(type)) {
    if (std::meta::identifier_of(enumerator) == name) {
      return enumerator;
    }
  }
  return {};
}

// True if one of the dialect namespaces defines a type with this name, a message if
// `want_message`, else an enum.
template <class Dialects>
consteval bool has_type_named(const Dialects& dialects, std::string_view name, bool want_message) {
  for (std::meta::info dialect : dialects) {
    const std::meta::info name_space = want_message ? message_namespace(dialect) : dialect;
    for (std::meta::info member : std::meta::members_of(name_space, std::meta::access_context::unchecked())) {
      if (std::meta::is_type(member) && std::meta::has_identifier(member) && std::meta::identifier_of(member) == name) {
        return want_message ? has_annotation<message>(member) : std::meta::is_enum_type(member);
      }
    }
  }
  return false;
}

}  // namespace detail

// clang-format would put a space into "[:Dialect:]::".
// clang-format off

/// True if the dialect, or a dialect it includes, has a message of this name:
///   mav::has_message<^^mavlink::common, "TIMESYNC">
template <std::meta::info Dialect, Name N>
inline constexpr bool has_message = detail::has_type_named([:Dialect:]::dialects, N.view(), true);

/// True if the dialect, or a dialect it includes, has an enum of this name.
template <std::meta::info Dialect, Name N>
inline constexpr bool has_enum = detail::has_type_named([:Dialect:]::dialects, N.view(), false);

// clang-format on

/// True if message M has a field of this name: mav::has_field<TIMESYNC, "target_system">.
template <Message M, Name N>
inline constexpr bool has_field = detail::field_named(^^M, N.view()) != std::meta::info{};

/// True if enum E has an enumerator of this name (the name as generated, without the enum's
/// prefix): mav::has_enumerator<MAV_TYPE, "QUADROTOR">.
template <class E, Name N>
  requires std::is_enum_v<E>
inline constexpr bool has_enumerator = detail::enumerator_named(^^E, N.view()) != std::meta::info{};

/// Assigns `value` to the field called N, if `msg` has one. Returns whether it has.
template <Name N, Message M, class V>
constexpr bool set(M& msg, const V& value) {
  if constexpr (has_field<M, N>) {
    msg.[:detail::field_named(^^M, N.view()):] = value;
    return true;
  } else {
    return false;
  }
}

/// The field called N, or `fallback` if `msg` has no such field.
template <Name N, Message M, class F>
constexpr auto get_or(const M& msg, const F& fallback) {
  if constexpr (has_field<M, N>) {
    return msg.[:detail::field_named(^^M, N.view()):];
  } else {
    return fallback;
  }
}

/// The enumerator of E called N, or `fallback` if E has none of that name.
template <class E, Name N>
  requires std::is_enum_v<E>
constexpr E enumerator_or(E fallback) {
  if constexpr (has_enumerator<E, N>) {
    return [:detail::enumerator_named(^^E, N.view()):];
  } else {
    return fallback;
  }
}

}  // namespace mav
