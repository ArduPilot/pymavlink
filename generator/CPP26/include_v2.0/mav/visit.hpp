/// @file
/// Decoding a frame whose message type is known only at run time.
///
/// mav::decode() needs the type. A logger, or anything else that treats all messages alike,
/// has only the frame; mav::visit() finds the type among the messages of a dialect, decodes
/// the frame and hands the message to a function that accepts any message type:
///
///     mav::visit<^^mavlink::common>(received.frame, [&](const auto& msg) {
///       mav::to_json(msg, sink);  // mav/text.hpp
///     });
///
/// The function is compiled once for every message of the dialect, with the decoder of each.
/// That is the price of handling them all; a program that needs a few messages is better off
/// with mav::decode() for those.
#pragma once

#include <meta>
#include <span>
#include <utility>
#include <vector>

#include "codec.hpp"
#include "entry.hpp"
#include "frame.hpp"
#include "reflect.hpp"

namespace mav {

namespace detail {

// The message structs of several dialect namespaces.
consteval std::vector<std::meta::info> messages_in_all(std::span<const std::meta::info> dialects) {
  std::vector<std::meta::info> messages;
  for (std::meta::info dialect : dialects) {
    for (std::meta::info type : messages_in(dialect)) {
      messages.push_back(type);
    }
  }
  return messages;
}

}  // namespace detail

// clang-format would put a space into "[:Dialect:]::".
// clang-format off

/// The message structs of a generated dialect (given as ^^mavlink::<dialect>) and of the
/// dialects it includes, to loop over with `template for`.
template <std::meta::info Dialect>
inline constexpr std::span<const std::meta::info> all_messages =
    std::define_static_array(detail::messages_in_all([:Dialect:]::dialects));

// clang-format on

/// Decodes `frame` as the message of the dialect that has its ID and calls `fn(msg)` with it.
/// Returns false, without calling `fn`, if the dialect has no message with that ID.
///
/// It does not look at the CRC or the signature: see mav::Received for those.
template <std::meta::info Dialect, class Fn>
constexpr bool visit(FrameView frame, Fn&& fn) {
  const MessageId id = frame.message_id();
  template for (constexpr std::meta::info type : all_messages<Dialect>) {
    if (id == id_of<typename[:type:]>) {
      typename[:type:] msg;
      if (!decode(frame, msg)) {
        return false;
      }
      fn(std::as_const(msg));
      return true;
    }
  }
  return false;
}

}  // namespace mav
