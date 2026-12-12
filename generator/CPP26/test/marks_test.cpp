// What the definitions mark as deprecated, superseded or work in progress (test/marks.xml):
// the marks can be read, and the compiler warns where the program names something marked,
// but only if it was asked to (MAV_WARN_DEPRECATED, MAV_WARN_SUPERSEDED, MAV_WARN_WIP).
// run.sh builds this file with and without them; NAME_MARKED adds the part that names.
#include "marks.hpp"

#include <array>
#include <cstddef>
#include <meta>
#include <span>
#include <string_view>
#include <utility>

#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/raw.hpp"
#include "mav/reflect.hpp"
#include "mav/visit.hpp"

namespace {

// Found by name through reflection, so that nothing marked is named here: with the warnings
// on, this part must build without one.
consteval std::meta::info member_named(std::meta::info scope, std::string_view name) {
  for (std::meta::info member : std::meta::members_of(scope, std::meta::access_context::unchecked())) {
    if (std::meta::has_identifier(member) && std::meta::identifier_of(member) == name) {
      return member;
    }
  }
  return ^^void;
}

consteval mav::Marks of_message(std::string_view name) {
  return mav::marks_of(member_named(^^mavlink::marks::msg, name));
}

consteval mav::Marks of_enum(std::string_view name) { return mav::marks_of(member_named(^^mavlink::marks, name)); }

consteval mav::Marks of_entry(std::string_view enum_name, std::string_view name) {
  for (std::meta::info entry : std::meta::enumerators_of(member_named(^^mavlink::marks, enum_name))) {
    if (std::meta::identifier_of(entry) == name) {
      return mav::marks_of(entry);
    }
  }
  return {};
}

constexpr bool is(const mav::Marks& marks, bool deprecated, bool superseded, bool wip, std::string_view since = {},
                  std::string_view replaced_by = {}) {
  return marks.deprecated == deprecated && marks.superseded == superseded && marks.wip == wip && marks.since == since &&
         marks.replaced_by == replaced_by;
}

static_assert(is(of_message("OLD_THING"), true, false, false, "2020-06", "NEW_THING"));
static_assert(is(of_message("FORMER_THING"), false, true, false, "2022-01", "NEW_THING"));
static_assert(is(of_message("DRAFT_THING"), false, false, true));
static_assert(is(of_message("NEW_THING"), false, false, false));
static_assert(is(mav::marks<mavlink::marks::msg::NEW_THING>, false, false, false));

static_assert(is(of_enum("OLD_MODE"), true, false, false, "2015-12", "NEW_MODE"));
static_assert(is(of_enum("NEW_MODE"), false, false, false));
static_assert(is(of_enum("DRAFT_MODE"), false, false, true));

// An entry has its own marks and those of its enum.
static_assert(is(of_entry("OLD_MODE", "ON"), true, false, false, "2015-12", "NEW_MODE"));
static_assert(is(of_entry("NEW_MODE", "PLAIN"), false, false, false));
static_assert(is(of_entry("NEW_MODE", "OLD"), true, false, false, "2021-06", "NEW_MODE_PLAIN"));
static_assert(is(of_entry("NEW_MODE", "BETTER_ELSEWHERE"), false, true, false, "2022-03", ""));
static_assert(is(of_entry("NEW_MODE", "DRAFT"), false, false, true));
static_assert(is(of_entry("DRAFT_MODE", "A"), false, false, true));

// The text of a mark is cut to what the library keeps, and no character in the middle: of
// letters that take two bytes each, 31 fit into 63 bytes.
static_assert(of_enum("WORDY_MODE").since == "2023-01" && of_enum("WORDY_MODE").replaced_by.size() == 62 &&
              of_enum("WORDY_MODE").replaced_by.ends_with("\u00e4"));

// An entry loses the words that its enum's name starts with, unless nothing would be left.
static_assert(std::to_underlying(mavlink::marks::LONE_NAME::LONE_NAME) == 0 &&
              std::to_underlying(mavlink::marks::LONE_NAME::LONE) == 1 &&
              std::to_underlying(mavlink::marks::LONE_NAME::TWO) == 2);

// A marked message is a message like any other: each of the dialect is put into a frame from
// its table entry and decoded by the library, which then has a variable of its type.
constexpr bool all_are_decoded() {
  int decoded = 0;
  for (const mav::Entry& entry : mavlink::marks::entries()) {
    const std::array<std::byte, 4> payload{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
    std::array<std::byte, mav::max_frame_size> out{};
    const std::size_t size =
        mav::encode_raw(entry, std::span(payload).first(entry.min_len < 4 ? 1 : 4), {1, 1}, 0, out);
    const auto frame = mav::FrameView::from(std::span<const std::byte>(out).first(size));
    decoded += frame && mav::visit<^^mavlink::marks>(*frame, [](const auto&) {});
  }
  return decoded == 4;
}
static_assert(all_are_decoded());

#ifdef NAME_MARKED
// Eight things that are marked, each named once: three deprecated, two superseded, three
// work in progress. A field of a marked enum, in a message that is not marked, is no naming.
[[maybe_unused]] constexpr bool named() {
  namespace d = mavlink::marks;
  const d::msg::NEW_THING plain{};
  const d::msg::OLD_THING old_thing{};
  const d::msg::FORMER_THING former_thing{};
  const d::msg::DRAFT_THING draft_thing{};
  const d::OLD_MODE old_mode{};
  const d::DRAFT_MODE draft_mode{};
  const d::NEW_MODE flags[]{d::NEW_MODE::PLAIN, d::NEW_MODE::OLD, d::NEW_MODE::BETTER_ELSEWHERE, d::NEW_MODE::DRAFT};
  return plain.old_mode == old_mode && old_thing.count == former_thing.count && draft_thing.mode == draft_mode &&
         flags[0] != flags[1];
}
static_assert(named());
#endif

}  // namespace
