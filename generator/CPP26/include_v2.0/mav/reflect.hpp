/// @file
/// What the library needs to know about a message type, read from its annotations.
#pragma once

#include <cstddef>
#include <meta>
#include <type_traits>

#include "annotations.hpp"
#include "types.hpp"

namespace mav {

namespace detail {

template <class A>
consteval bool has_annotation(std::meta::info item) {
  return !std::meta::annotations_of_with_type(item, ^^A).empty();
}

template <class A>
consteval A annotation(std::meta::info item) {
  return std::meta::extract<A>(std::meta::annotations_of_with_type(item, ^^A)[0]);
}

// The fields of a message struct, in declaration (XML) order.
consteval auto fields(std::meta::info type) {
  return std::define_static_array(std::meta::nonstatic_data_members_of(type, std::meta::access_context::unchecked()));
}

}  // namespace detail

/// A generated message struct: an aggregate that carries a mav::message annotation.
template <class M>
concept Message = std::is_aggregate_v<M> && detail::has_annotation<message>(^^M);

/// The mav::message annotation of M: ID, CRC_EXTRA and payload lengths.
template <Message M>
inline constexpr message message_info = detail::annotation<message>(^^M);

/// The message ID of M, to compare with FrameView::message_id() or to look up in a Table.
template <Message M>
inline constexpr MessageId id_of = MessageId{message_info<M>.id};

}  // namespace mav
