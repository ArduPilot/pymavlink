/// @file
/// MAVLink 2 message signing.
///
/// A signed frame ends with 13 more bytes after the CRC: a link ID, a 48-bit timestamp and
/// the first 48 bits of SHA-256(key, frame up to and including the CRC, link ID, timestamp).
/// The timestamp counts units of 10 microseconds since 2015-01-01 UTC and must grow with every
/// frame sent on a link.
///
/// The state of one link is a SigningLink (key, link ID, timestamp), owned by the caller and
/// shared by the two directions:
///
///     mav::SigningLink signing{.key = key, .link_id = 1, .timestamp = now};
///     mav::Sender sender{{1, 1}, &signing};      // signs every frame
///     mav::Receiver<> receiver{table, &signing}; // reports the signature of every frame
///
/// A signature is never a reason for the library to drop a frame; it reports what it found.
///
/// Two things are the caller's to get right:
///
/// - The timestamp of every link that has a key must follow a clock, also on a link that
///   only receives. It is what makes an old frame old: a receiver whose timestamp stands
///   still accepts, from a sender it has not heard yet, a frame recorded long ago.
/// - Links that use the same key should share one SigningStreams (see mav::Receiver).
///   Otherwise a frame accepted on one link is accepted once more on each of the others.
///
/// Nothing here is synchronised. A SigningLink used by a sender and a receiver on different
/// threads, or a SigningStreams shared by receivers on different threads, needs a lock around
/// each use.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "frame.hpp"
#include "sha256.hpp"

namespace mav {

/// The secret both ends share.
using SigningKey = std::array<std::byte, 32>;

struct SigningLink;

namespace detail {
constexpr void append_signature(std::span<std::byte> out, std::size_t size, SigningLink& link);
}

/// Signing state of one link, owned by the caller.
struct SigningLink {
  SigningKey key;        ///< The same on both ends of the link.
  std::uint8_t link_id;  ///< Tells the links of one system apart; any number, but one per link.
  /// The timestamp of the next frame to send, and the time a first frame of a new sender is
  /// measured against. The library only ever moves it forward. The caller sets it from a
  /// clock (never below its current value), regularly and not only at the start, and must
  /// keep it across restarts, so that it never goes back.
  std::uint64_t timestamp;
  /// Not for the caller to set. The encoder reaches the code that signs only through this
  /// pointer, so a program that has no SigningLink does not carry the hash.
  void (*sign)(std::span<std::byte> out, std::size_t size, SigningLink& link) = &detail::append_signature;
};

namespace detail {

inline constexpr std::size_t signature_hash_size = 6;
inline constexpr std::size_t signature_stamp_size = 7;  // link ID and timestamp, the hashed part of the block

// The signature of a frame: `frame_and_stamp` is everything from the start byte up to and
// including the link ID and timestamp that follow the CRC.
constexpr std::array<std::byte, signature_hash_size> signature_of(const SigningKey& key,
                                                                  std::span<const std::byte> frame_and_stamp) {
  Sha256 hash;
  hash.update(key);
  hash.update(frame_and_stamp);
  const Sha256::Digest digest = hash.finish();
  std::array<std::byte, signature_hash_size> signature{};
  for (std::size_t i = 0; i < signature.size(); ++i) {
    signature[i] = digest[i];
  }
  return signature;
}

// The last timestamp of one sender.
struct SigningStream {
  SystemId system;
  ComponentId component;
  std::uint8_t link_id;
  std::uint64_t timestamp;
};

// A new sender is refused if its timestamp is more than this behind ours: one minute.
inline constexpr std::uint64_t signing_max_lag = 60u * 100'000u;

// Appends the signature block to an encoded frame of `size` bytes in `out`, whose header
// already carries iflag_signed. Uses and advances the link's timestamp.
constexpr void append_signature(std::span<std::byte> out, std::size_t size, SigningLink& link) {
  out[size] = static_cast<std::byte>(link.link_id);
  for (std::size_t i = 0; i < 6; ++i) {
    out[size + 1 + i] = static_cast<std::byte>(link.timestamp >> (8 * i));
  }
  ++link.timestamp;
  const auto signature = signature_of(link.key, out.first(size + signature_stamp_size));
  for (std::size_t i = 0; i < signature.size(); ++i) {
    out[size + signature_stamp_size + i] = signature[i];
  }
}

}  // namespace detail

/// What the signature check of a frame found. Only `good` means the frame is authentic.
enum class SignatureStatus : std::uint8_t {
  not_checked,  ///< Nobody looked: the link has no key, or the frame's CRC was already bad.
  good,
  unsigned_frame,    ///< The frame has no signature.
  bad,               ///< Signed with another key, or altered.
  replayed,          ///< Timestamp not newer than the last one from the same sender.
  too_old,           ///< First frame from a sender, with a timestamp far behind ours.
  too_many_senders,  ///< A new sender, and all N places are taken by senders heard in the last minute.
};

namespace detail {

// The check behind SigningStreams::verify(), written once for every N. `streams` is the whole
// table, of which the first `count` places are in use.
constexpr SignatureStatus verify_signature(FrameView frame, SigningLink& link, std::span<SigningStream> streams,
                                           std::size_t& count) {
  if (!frame.is_signed()) {
    return SignatureStatus::unsigned_frame;
  }
  const std::span<const std::byte> all = frame.bytes();
  const std::size_t hash_at = all.size() - signature_hash_size;
  const auto expected = signature_of(link.key, all.first(hash_at));
  // Compare without stopping at the first difference, so that timing tells nothing.
  std::byte difference{0};
  for (std::size_t i = 0; i < expected.size(); ++i) {
    difference |= expected[i] ^ all[hash_at + i];
  }
  if (difference != std::byte{0}) {
    return SignatureStatus::bad;
  }

  const SigningStream seen{frame.system_id(), frame.component_id(), frame.signature_link_id(),
                           frame.signature_timestamp()};
  SigningStream* stream = nullptr;
  SigningStream* silent = nullptr;  // a sender not heard for over a minute
  for (SigningStream& known : streams.first(count)) {
    if (known.system == seen.system && known.component == seen.component && known.link_id == seen.link_id) {
      stream = &known;
    } else if (known.timestamp + signing_max_lag < link.timestamp) {
      silent = &known;
    }
  }
  if (stream != nullptr) {
    if (seen.timestamp <= stream->timestamp) {
      return SignatureStatus::replayed;
    }
  } else {
    if (seen.timestamp + signing_max_lag < link.timestamp) {
      return SignatureStatus::too_old;
    }
    if (count < streams.size()) {
      stream = &streams[count++];
    } else if (silent != nullptr) {
      // Its place can be taken: every frame it sent is by now too old for a new sender, so
      // forgetting it does not let any of them in again.
      stream = silent;
    } else {
      return SignatureStatus::too_many_senders;
    }
  }
  *stream = seen;
  if (seen.timestamp > link.timestamp) {
    link.timestamp = seen.timestamp;
  }
  return SignatureStatus::good;
}

}  // namespace detail

/// The last timestamps seen from up to N senders, to refuse replayed frames. A sender is a
/// (system, component, link ID) triple. Owned by the caller.
///
/// When all N places are taken, a new sender takes the place of one that was not heard for
/// over a minute, if there is one.
template <std::size_t N = 16>
class SigningStreams {
 public:
  /// A new sender is refused if its timestamp is more than this behind ours: one minute.
  static constexpr std::uint64_t max_lag = detail::signing_max_lag;

  /// Checks the signature of `frame` and its timestamp. A frame that is accepted updates the
  /// sender's last timestamp, and moves the link's own timestamp up to it if it is ahead.
  constexpr SignatureStatus verify(FrameView frame, SigningLink& link) {
    return detail::verify_signature(frame, link, streams_, count_);
  }

  /// The number of senders remembered.
  constexpr std::size_t size() const { return count_; }

  /// Forgets all senders. Frames they sent in the last minute can then be replayed.
  constexpr void clear() { count_ = 0; }

 private:
  friend class SigningStreamsRef;

  std::array<detail::SigningStream, N> streams_{};
  std::size_t count_ = 0;
};

/// Points to a SigningStreams of any size, for receivers that share one. Empty by default.
class SigningStreamsRef {
 public:
  constexpr SigningStreamsRef() = default;

  /// Refers to `streams`, which must outlive every use of the reference.
  template <std::size_t N>
  constexpr SigningStreamsRef(SigningStreams<N>& streams) : streams_(streams.streams_), count_(&streams.count_) {}

  /// False for a reference that points to nothing.
  constexpr explicit operator bool() const { return count_ != nullptr; }

  /// As SigningStreams::verify().
  constexpr SignatureStatus verify(FrameView frame, SigningLink& link) const {
    return detail::verify_signature(frame, link, streams_, *count_);
  }

 private:
  std::span<detail::SigningStream> streams_;
  std::size_t* count_ = nullptr;
};

}  // namespace mav
