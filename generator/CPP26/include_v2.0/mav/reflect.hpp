/// @file
/// What the library needs to know about a message type, read from its annotations.
#pragma once

#include <cstddef>
#include <meta>
#include <string_view>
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

// Where the messages of a dialect namespace are: in its namespace `msg`, as the generator
// writes them (mavlink::common::msg::HEARTBEAT), or in the namespace itself if it has none.
consteval std::meta::info message_namespace(std::meta::info name_space) {
  for (std::meta::info member : std::meta::members_of(name_space, std::meta::access_context::unchecked())) {
    if (std::meta::is_namespace(member) && !std::meta::is_namespace_alias(member) &&
        std::meta::has_identifier(member) && std::meta::identifier_of(member) == std::string_view{"msg"}) {
      return member;
    }
  }
  return name_space;
}

// The fields of a message struct, in declaration (XML) order.
consteval auto fields(std::meta::info type) {
  return std::define_static_array(std::meta::nonstatic_data_members_of(type, std::meta::access_context::unchecked()));
}

}  // namespace detail

/// What the definitions say about the standing of a message, an enum or an enum entry.
struct Marks {
  bool deprecated = false;  ///< It should not be used any more and may be removed.
  bool superseded = false;  ///< There is something better in its place, but it stays supported.
  bool wip = false;         ///< Work in progress: it may change or go away.
  /// Since when it is deprecated or superseded, as "2020-06"; empty if it is neither.
  std::string_view since;
  /// What to use in its place; empty if the definitions name nothing.
  std::string_view replaced_by;
};

/// The marks of a message struct, an enum or an enumerator, given as a reflection
/// (`mav::marks_of(^^msg::MISSION_ITEM)`). An enumerator also has the marks of its enum.
consteval Marks marks_of(std::meta::info item) {
  Marks marks{};
  if (std::meta::is_enumerator(item)) {
    marks = marks_of(std::meta::type_of(item));
  } else {
    item = std::meta::dealias(item);
  }
  const auto text = [](const char* chars) {
    const std::string_view view{chars};
    return std::string_view{std::define_static_string(view), view.size()};
  };
  if (detail::has_annotation<superseded>(item)) {
    const superseded mark = detail::annotation<superseded>(item);
    marks.superseded = true;
    marks.since = text(mark.since);
    marks.replaced_by = text(mark.replaced_by);
  }
  if (detail::has_annotation<deprecated>(item)) {
    const deprecated mark = detail::annotation<deprecated>(item);
    marks.deprecated = true;
    marks.since = text(mark.since);
    marks.replaced_by = text(mark.replaced_by);
  }
  marks.wip = marks.wip || detail::has_annotation<wip_t>(item);
  return marks;
}

/// The marks of a message struct or an enum, given as a type.
template <class T>
inline constexpr Marks marks = marks_of(^^T);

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
