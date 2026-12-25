/// @file
/// What the frame layer knows about a message without decoding it, and tables of that.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <meta>
#include <span>
#include <vector>

#include "reflect.hpp"

namespace mav {

/// What a parser or a router needs to know about one message, without its type: enough to
/// check the CRC and to find the target. 12 bytes of constant data per message.
struct Entry {
  MessageId id;                          ///< The key a Table is sorted by.
  std::uint8_t crc_extra;                ///< Checksum seed of the message.
  std::uint8_t min_len;                  ///< Payload length without extension fields.
  std::uint8_t max_len;                  ///< Payload length with all fields.
  bool has_target_system;                ///< The message has a target system field.
  bool has_target_component;             ///< The message has a target component field.
  std::uint8_t target_system_offset;     ///< In the payload; meaningful only with the flag.
  std::uint8_t target_component_offset;  ///< Likewise.
};

namespace detail {

consteval Entry entry_of(std::meta::info type) {
  const message info = annotation<message>(type);
  Entry entry{};
  entry.id = MessageId{info.id};
  entry.crc_extra = info.crc_extra;
  entry.min_len = info.min_len;
  entry.max_len = info.max_len;
  for (std::meta::info field : std::meta::nonstatic_data_members_of(type, std::meta::access_context::unchecked())) {
    if (has_annotation<target_system_t>(field)) {
      entry.has_target_system = true;
      entry.target_system_offset = annotation<wire>(field).offset;
    }
    if (has_annotation<target_component_t>(field)) {
      entry.has_target_component = true;
      entry.target_component_offset = annotation<wire>(field).offset;
    }
  }
  return entry;
}

consteval void sort_by_id(std::vector<Entry>& entries) {
  for (std::size_t i = 1; i < entries.size(); ++i) {
    for (std::size_t j = i; j > 0 && entries[j - 1].id > entries[j].id; --j) {
      std::swap(entries[j - 1], entries[j]);
    }
  }
}

// Every message struct of a dialect namespace, in declaration order: those declared in its
// namespace `msg`, where the generator puts them, or in the namespace itself if it has none.
consteval std::vector<std::meta::info> messages_in(std::meta::info name_space) {
  std::vector<std::meta::info> messages;
  for (std::meta::info member :
       std::meta::members_of(message_namespace(name_space), std::meta::access_context::unchecked())) {
    if (std::meta::is_type(member) && !std::meta::is_type_alias(member) && has_annotation<message>(member)) {
      messages.push_back(member);
    }
  }
  return messages;
}

// Their entries, sorted by ID.
consteval std::vector<Entry> entries_in(std::meta::info name_space) {
  std::vector<Entry> entries;
  for (std::meta::info type : messages_in(name_space)) {
    entries.push_back(entry_of(type));
  }
  sort_by_id(entries);
  return entries;
}

// Not constexpr on purpose: reaching it during constant evaluation stops the build.
void two_messages_share_an_id_but_differ();

}  // namespace detail

/// The entry of one message.
template <Message M>
inline constexpr Entry entry_of = detail::entry_of(^^M);

/// The entries of a list of messages, sorted by ID.
template <Message... Ms>
inline constexpr std::array<Entry, sizeof...(Ms)> entries_of = [] {
  std::vector<Entry> sorted{entry_of<Ms>...};
  detail::sort_by_id(sorted);
  std::array<Entry, sizeof...(Ms)> result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] = sorted[i];
  }
  return result;
}();

/// The entries of the messages defined in one dialect namespace, sorted by ID:
///   mav::dialect_entries<^^mavlink::common>
/// Messages of the dialects it includes are not among them (HEARTBEAT belongs to `minimal`);
/// the entries() function of a generated dialect gives the whole set.
template <std::meta::info Namespace>
inline constexpr std::span<const Entry> dialect_entries = std::define_static_array(detail::entries_in(Namespace));

/// The message structs defined in one dialect namespace, to loop over with `template for`.
/// As above, without the messages of included dialects.
template <std::meta::info Namespace>
inline constexpr std::span<const std::meta::info> dialect_messages =
    std::define_static_array(detail::messages_in(Namespace));

/// Several sorted entry lists as one. A message that appears in more than one list is kept
/// once; two different messages with one ID do not compile.
consteval std::span<const Entry> merge_entries(std::initializer_list<std::span<const Entry>> lists) {
  std::vector<Entry> all;
  for (std::span<const Entry> list : lists) {
    all.insert(all.end(), list.begin(), list.end());
  }
  std::sort(all.begin(), all.end(), [](const Entry& a, const Entry& b) { return a.id < b.id; });
  // The same message reached through two dialects is kept once.
  std::vector<Entry> merged;
  for (const Entry& entry : all) {
    if (merged.empty() || merged.back().id != entry.id) {
      merged.push_back(entry);
    } else if (merged.back().crc_extra != entry.crc_extra || merged.back().max_len != entry.max_len) {
      detail::two_messages_share_an_id_but_differ();
    }
  }
  return std::define_static_array(merged);
}

/// The set of messages a link understands. Does not own the entries; they must be sorted by
/// ID and outlive the table. Usually built once, at compile time, from a generated dialect:
///
///     constexpr mav::Table table{mavlink::common::entries()};
///
/// or from a chosen few messages, to keep the table small:
///
///     constexpr mav::Table table{mav::entries_of<HEARTBEAT, COMMAND_LONG>};
class Table {
 public:
  /// An empty table: every message is unknown.
  constexpr Table() = default;
  /// A table of these entries, which must be sorted by ID: mav::entries_of,
  /// mav::dialect_entries and the entries() of a generated dialect are.
  constexpr explicit Table(std::span<const Entry> sorted_entries) : entries_(sorted_entries) {}

  /// The entry of the message with this ID, or null if the table does not have it.
  /// A binary search.
  constexpr const Entry* find(MessageId id) const {
    std::size_t low = 0;
    std::size_t high = entries_.size();
    while (low < high) {
      const std::size_t middle = low + (high - low) / 2;
      if (entries_[middle].id < id) {
        low = middle + 1;
      } else {
        high = middle;
      }
    }
    return (low < entries_.size() && entries_[low].id == id) ? &entries_[low] : nullptr;
  }

  /// The number of messages in the table.
  constexpr std::size_t size() const { return entries_.size(); }

 private:
  std::span<const Entry> entries_;
};

}  // namespace mav
