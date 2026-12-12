/// @file
/// Decides to which links a frame goes. It reads the frame's addresses only: no decoding, no
/// copying, no I/O. Sending the bytes is the caller's business.
///
///     mav::Router<64> router{0b0111};  // links 0, 1 and 2 exist
///
///     // for a frame the parser of link `from` delivered:
///     if (received.crc != mav::CrcStatus::bad) {
///       const mav::LinkMask to = router.route(received.frame, received.entry, from);
///       // write received.frame.bytes() to every link whose bit is set in `to`
///     }
///
/// Which frames to trust is the caller's decision: route() learns the sender's place from
/// every frame it is given, so give it only frames that passed the checks that matter.
#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#include "address.hpp"
#include "entry.hpp"
#include "frame.hpp"
#include "types.hpp"

namespace mav {

/// A set of links: bit n stands for link n. Up to 32 links.
using LinkMask = std::uint32_t;

/// Remembers on which links each sender was heard, and routes by that.
///
/// Capacity is the number of table slots and must be a power of two. Every (system, component)
/// heard takes one slot and every system one more, so leave room: the table works best at most
/// half full.
///
/// The router has no clock. The caller calls tick() at a steady pace, for example once every
/// few seconds; a sender not heard on a link for two ticks is forgotten there.
///
/// A full table learns nobody new until a tick makes room; senders already in it stay
/// reachable. Where frames are not signed, anybody on a link can invent senders and fill it,
/// more so with 32-bit system IDs: choose Capacity with that in mind and watch refused().
template <std::size_t Capacity>
class Router {
  static_assert(std::has_single_bit(Capacity), "Capacity must be a power of two");

 public:
  /// `links` is the set of links that exist; broadcasts go to all of them.
  constexpr explicit Router(LinkMask links) : links_(links) {}

  /// Changes the set of links that exist, when one comes or goes.
  constexpr void set_links(LinkMask links) { links_ = links; }

  /// Notes that `source` was heard on `link`. Returns false if the table is full or there is
  /// no such link number (they go from 0 to 31).
  /// Call it only for frames that are trusted: good CRC, and good signature where required.
  constexpr bool learn(Address source, unsigned link) {
    const LinkMask bit = bit_of(link);
    if (bit == 0) {
      return false;
    }
    // The second record, with component 0, collects the links of the whole system.
    const bool learned = mark(source, bit) & mark({source.system, 0}, bit);
    refused_ += !learned;
    return learned;
  }

  /// The links on which `target` can be reached. Zero if it was never heard.
  /// A component that is not known is looked for by its system alone.
  constexpr LinkMask links_of(Address target) const {
    if (target.component != 0) {
      if (const Slot* slot = find(target)) {
        return slot->now | slot->before;
      }
    }
    const Slot* slot = find({target.system, 0});
    return slot ? (slot->now | slot->before) : 0;
  }

  /// The links a frame sent to `target` and received on `source_link` goes out on:
  /// all others for a broadcast, else those where the target was heard. Never the link it
  /// came from.
  constexpr LinkMask route(Address target, unsigned source_link) const {
    const LinkMask all = target.system == 0 ? links_ : links_of(target);
    return all & links_ & ~bit_of(source_link);
  }

  /// learn() and route() for one received frame. A sender the table has no room for is
  /// counted in refused(); its frame is routed all the same.
  constexpr LinkMask route(FrameView frame, const Entry* entry, unsigned source_link) {
    learn(source_of(frame), source_link);
    return route(target_of(frame, entry), source_link);
  }

  /// Ages what was learned: links heard since the last tick are kept, older ones dropped.
  constexpr void tick() {
    for (Slot& slot : slots_) {
      slot.before = slot.now;
      slot.now = 0;
    }
    for (std::size_t i = 0; i < Capacity;) {
      if (slots_[i].used && slots_[i].before == 0) {
        erase(i);  // moves a later record here, so look at this slot again
      } else {
        ++i;
      }
    }
  }

  /// Number of records in the table.
  constexpr std::size_t size() const { return used_; }

  /// How many times a sender could not be learned because the table was full.
  constexpr std::uint32_t refused() const { return refused_; }

 private:
  struct Slot {
    Address address{};
    bool used = false;
    LinkMask now = 0;     // links heard on since the last tick
    LinkMask before = 0;  // links heard on between the two ticks before
  };

  // The bit of a link, or none for a number that is not a link.
  static constexpr LinkMask bit_of(unsigned link) { return link < 32 ? LinkMask{1} << link : 0; }

  // Open addressing with linear probing: a record lives in its home slot or the next free
  // one after it.
  static constexpr std::size_t home(Address a) {
    const std::uint32_t mixed = (a.system * 0x9e3779b1u) ^ (a.component * 0x85ebca6bu);
    return (mixed ^ (mixed >> 15)) & (Capacity - 1);
  }

  constexpr const Slot* find(Address a) const {
    for (std::size_t i = home(a), n = 0; n < Capacity && slots_[i].used; i = (i + 1) & (Capacity - 1), ++n) {
      if (slots_[i].address == a) {
        return &slots_[i];
      }
    }
    return nullptr;
  }

  constexpr bool mark(Address a, LinkMask bit) {
    std::size_t i = home(a);
    for (std::size_t n = 0; n < Capacity && slots_[i].used; i = (i + 1) & (Capacity - 1), ++n) {
      if (slots_[i].address == a) {
        slots_[i].now |= bit;
        return true;
      }
    }
    if (used_ + 1 >= Capacity) {
      return false;  // one slot always stays free, so that a search ends
    }
    slots_[i] = Slot{a, true, bit, 0};
    ++used_;
    return true;
  }

  // Removes the record in slot `hole` and closes the gap, so that every record that probed
  // past this slot can still be found.
  constexpr void erase(std::size_t hole) {
    for (std::size_t i = (hole + 1) & (Capacity - 1); slots_[i].used; i = (i + 1) & (Capacity - 1)) {
      // The record in i may move back to the hole unless its home lies after the hole on the
      // way to i.
      const std::size_t from_home_to_i = (i - home(slots_[i].address)) & (Capacity - 1);
      const std::size_t from_hole_to_i = (i - hole) & (Capacity - 1);
      if (from_home_to_i >= from_hole_to_i) {
        slots_[hole] = slots_[i];
        hole = i;
      }
    }
    slots_[hole] = Slot{};
    --used_;
  }

  LinkMask links_;
  std::size_t used_ = 0;
  std::uint32_t refused_ = 0;
  std::array<Slot, Capacity> slots_{};
};

}  // namespace mav
