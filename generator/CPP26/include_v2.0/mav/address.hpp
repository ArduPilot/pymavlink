/// @file
/// Addresses: who a message or a frame is for, and who sent a frame, without naming the
/// target fields. The fields are found by their annotations, not by their names.
#pragma once

#include <cstdint>
#include <meta>
#include <span>

#include "annotations.hpp"
#include "entry.hpp"
#include "frame.hpp"
#include "reflect.hpp"
#include "types.hpp"

namespace mav {

namespace detail {

// The field of M that carries annotation A, or a null reflection.
template <class A>
consteval std::meta::info field_with(std::meta::info message) {
  for (std::meta::info field : fields(message)) {
    if (has_annotation<A>(field)) {
      return field;
    }
  }
  return {};
}

}  // namespace detail

/// A message that is sent to somebody: it has a target system field.
template <class M>
concept Targeted = Message<M> && detail::field_with<target_system_t>(^^M) != std::meta::info{};

/// A message that also names a component of the target system.
template <class M>
concept ComponentTargeted = Targeted<M> && detail::field_with<target_component_t>(^^M) != std::meta::info{};

/// The address `msg` is for. The component is zero if the message has no such field.
template <Targeted M>
constexpr Address target(const M& msg) {
  Address to{msg.[:detail::field_with<target_system_t>(^^M):], 0};
  if constexpr (ComponentTargeted<M>) {
    to.component = msg.[:detail::field_with<target_component_t>(^^M):];
  }
  return to;
}

/// Addresses `msg` to `to`. The component is dropped if the message has no field for it.
template <Targeted M>
constexpr void set_target(M& msg, Address to) {
  msg.[:detail::field_with<target_system_t>(^^M):] = to.system;
  if constexpr (ComponentTargeted<M>) {
    msg.[:detail::field_with<target_component_t>(^^M):] = to.component;
  }
}

/// Who sent the frame.
constexpr Address source_of(FrameView frame) { return {frame.system_id(), frame.component_id()}; }

/// The address a frame is sent to; zero means "all". The target system comes from the extended
/// header if the frame has one, else from the payload at the place `entry` names. Without an
/// entry (unknown message) only a header target can be seen.
constexpr Address target_of(FrameView frame, const Entry* entry) {
  Address target{0, 0};
  if (entry != nullptr) {
    const std::span<const std::byte> payload = frame.payload();
    // A field beyond the bytes that were sent was trimmed, so it is zero.
    if (entry->has_target_system && entry->target_system_offset < payload.size()) {
      target.system = static_cast<std::uint8_t>(payload[entry->target_system_offset]);
    }
    if (entry->has_target_component && entry->target_component_offset < payload.size()) {
      target.component = static_cast<std::uint8_t>(payload[entry->target_component_offset]);
    }
  }
  if (const auto wide = frame.header_target()) {
    target.system = *wide;
  }
  return target;
}

}  // namespace mav
