/// @file
/// Link statistics from the sequence numbers of received frames.
///
/// Every sender numbers its frames 0 to 255 and round again, so a gap in the numbers of one
/// sender means frames were lost on the way. Senders are told apart by system and component:
/// each has a counter of its own.
///
///     mav::SequenceTracker<> tracker;  // one per link
///     // for every frame whose CRC is not bad:
///     tracker.note(received.frame);
///     // tracker.total().lost of tracker.total().received + tracker.total().lost were lost
///
/// What the numbers cannot tell: a sender that restarts looks like a loss of up to 127 frames
/// or like one frame out of order, and a loss of 256 frames in a row looks like none.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "address.hpp"
#include "frame.hpp"
#include "types.hpp"

namespace mav {

/// Counters of one sender, or of all senders together.
struct SequenceStats {
  std::uint32_t received = 0;      ///< Frames seen.
  std::uint32_t lost = 0;          ///< Frames that never came: the sum of the gaps in the numbers.
  std::uint32_t out_of_order = 0;  ///< Frames numbered at or behind the last one: late, or sent twice.
};

/// Follows the sequence numbers of up to N senders on one link. Owned by the caller; no clock,
/// no allocation.
template <std::size_t N = 16>
class SequenceTracker {
 public:
  /// One sender and its counters.
  struct Sender {
    Address source;
    std::uint8_t last = 0;  ///< The highest sequence number seen, in the order of arrival.
    SequenceStats stats;
  };

  /// Notes one frame of `source`. Returns how many frames were lost just before it.
  /// The first frame of a sender counts as no loss. A frame of a sender there is no room
  /// for is counted in total() as received and nothing else.
  constexpr std::uint8_t note(Address source, std::uint8_t sequence) {
    ++total_.received;
    Sender* sender = find(source);
    if (sender == nullptr) {
      if (count_ < N) {
        senders_[count_++] = Sender{source, sequence, {.received = 1}};
      }
      return 0;
    }
    ++sender->stats.received;
    // 0 for the number that follows the last one; 128 and up for one at or behind it.
    const std::uint8_t gap = static_cast<std::uint8_t>(sequence - sender->last - 1);
    if (gap >= 128) {
      ++sender->stats.out_of_order;
      ++total_.out_of_order;
      return 0;
    }
    sender->last = sequence;
    sender->stats.lost += gap;
    total_.lost += gap;
    return gap;
  }

  /// The same for a received frame. Give it frames that passed the CRC check only: a damaged
  /// frame has a damaged number.
  constexpr std::uint8_t note(FrameView frame) { return note(source_of(frame), frame.sequence()); }

  /// The counters of all senders together.
  constexpr const SequenceStats& total() const { return total_; }

  /// The senders followed, in the order they were first heard.
  constexpr std::span<const Sender> senders() const { return std::span<const Sender>(senders_).first(count_); }

  /// Forgets all senders and counters, for example after the link was reopened.
  constexpr void clear() {
    count_ = 0;
    total_ = {};
  }

 private:
  constexpr Sender* find(Address source) {
    for (std::size_t i = 0; i < count_; ++i) {
      if (senders_[i].source == source) {
        return &senders_[i];
      }
    }
    return nullptr;
  }

  std::array<Sender, N> senders_{};
  std::size_t count_ = 0;
  SequenceStats total_;
};

}  // namespace mav
