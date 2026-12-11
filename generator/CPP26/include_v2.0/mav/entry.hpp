// What the frame layer knows about a message without decoding it, and tables of that.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <meta>
#include <span>
#include <vector>

#include "reflect.hpp"

namespace mav {

struct Entry {
  std::uint32_t id;
  std::uint8_t crc_extra;
  std::uint8_t min_len;
  std::uint8_t max_len;
  bool has_target_system;
  bool has_target_component;
  std::uint8_t target_system_offset;     // in the payload; meaningful only with the flag
  std::uint8_t target_component_offset;  // likewise
};

namespace detail {

consteval Entry entry_of(std::meta::info type) {
  const message info = annotation<message>(type);
  Entry entry{.id = info.id, .crc_extra = info.crc_extra, .min_len = info.min_len, .max_len = info.max_len};
  for (std::meta::info field :
       std::meta::nonstatic_data_members_of(type, std::meta::access_context::unchecked())) {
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

// Entries of every message struct declared directly in a namespace, sorted by ID.
consteval std::vector<Entry> entries_in(std::meta::info name_space) {
  std::vector<Entry> entries;
  for (std::meta::info member : std::meta::members_of(name_space, std::meta::access_context::unchecked())) {
    if (std::meta::is_type(member) && !std::meta::is_type_alias(member) && has_annotation<message>(member)) {
      entries.push_back(entry_of(member));
    }
  }
  sort_by_id(entries);
  return entries;
}

}  // namespace detail

// The entry of one message.
template <Message M>
inline constexpr Entry entry_of = detail::entry_of(^^M);

// The entries of a list of messages, sorted by ID.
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

// The entries of all messages of a dialect namespace, sorted by ID:
//   mav::dialect_entries<^^mavlink::common>
template <std::meta::info Namespace>
inline constexpr std::span<const Entry> dialect_entries = std::define_static_array(detail::entries_in(Namespace));

// A set of entries a link understands. Does not own them; they must be sorted by ID.
class Table {
 public:
  constexpr Table() = default;
  constexpr explicit Table(std::span<const Entry> sorted_entries) : entries_(sorted_entries) {}

  constexpr const Entry* find(std::uint32_t id) const {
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

  constexpr std::size_t size() const { return entries_.size(); }

 private:
  std::span<const Entry> entries_;
};

}  // namespace mav
