// Every dialect at once (all.xml): the headers must compile together and give one table.
// This is where an enum that several dialects add to (MAV_CMD) shows up.
#include <type_traits>

#include "all.hpp"
#include "mav/entry.hpp"
#include "mav/features.hpp"

constexpr mav::Table table{mavlink::all::entries()};

// One MAV_CMD for everybody, with the entries of every dialect that adds to it.
static_assert(std::is_same_v<mavlink::common::MAV_CMD, mavlink::ardupilotmega::MAV_CMD>);
static_assert(std::is_same_v<mavlink::common::MAV_CMD, mavlink::all::MAV_CMD>);
static_assert(mav::has_enum<^^mavlink::common, "MAV_CMD"> && mav::has_enum<^^mavlink::all, "MAV_CMD">);
static_assert(mav::has_enumerator<mavlink::common::MAV_CMD, "NAV_WAYPOINT">);               // from common
static_assert(mav::has_enumerator<mavlink::common::MAV_CMD, "DO_SET_RESUME_REPEAT_DIST">);  // from ardupilotmega

// Messages of dialects that do not include each other are all in the table.
static_assert(table.find(mav::id_of<mavlink::minimal::msg::HEARTBEAT>)->max_len == 9);
static_assert(table.find(mav::id_of<mavlink::common::msg::TIMESYNC>)->has_target_system);
static_assert(mav::has_message<^^mavlink::all, "TIMESYNC"> && !mav::has_message<^^mavlink::minimal, "TIMESYNC">);

int main() {}
