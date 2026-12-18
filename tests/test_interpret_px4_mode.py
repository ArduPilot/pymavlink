#!/usr/bin/env python3


"""Unit tests for PX4 flight mode mapping and decoding in mavutil."""

import unittest

from pymavlink import mavutil


# Expected (custom_main_mode, custom_sub_mode) pairs per PX4's px4_custom_mode.h,
# including legacy names preserved for backwards compatibility.
EXPECTED_PX4_MODES = {
    "MANUAL":          (1, 0),
    "ALTCTL":          (2, 0),
    "POSCTL":          (3, 0),
    "ORBIT":           (3, 1),
    "POSITION_SLOW":   (3, 2),
    "READY":           (4, 1),
    "TAKEOFF":         (4, 2),
    "LOITER":          (4, 3),
    "MISSION":         (4, 4),
    "RTL":             (4, 5),
    "LAND":            (4, 6),
    "RTGS":            (4, 7),
    "FOLLOWME":        (4, 8),
    "PRECLAND":        (4, 9),
    "VTOL_TAKEOFF":    (4, 10),
    "EXTERNAL1":       (4, 11),
    "EXTERNAL2":       (4, 12),
    "EXTERNAL3":       (4, 13),
    "EXTERNAL4":       (4, 14),
    "EXTERNAL5":       (4, 15),
    "EXTERNAL6":       (4, 16),
    "EXTERNAL7":       (4, 17),
    "EXTERNAL8":       (4, 18),
    "GUIDED_COURSE":   (4, 19),
    "DESCEND":         (4, 20),
    "ACRO":            (5, 0),
    "OFFBOARD":        (6, 0),
    "STABILIZED":      (7, 0),
    "RATTITUDE":       (8, 0),
    "TERMINATION":     (10, 0),
    "ALTITUDE_CRUISE": (11, 0),
    "MANUAL_PARKING":  (12, 0),
}

# Modes emitted by PX4 in HEARTBEAT / HIGH_LATENCY2 that cannot be selected via
# VEHICLE_CMD_DO_SET_MODE (ORBIT falls back to POSCTL; the rest are rejected).
DECODE_ONLY_PX4_MODES = {
    "ORBIT",
    "READY",
    "VTOL_TAKEOFF",
    "DESCEND",
    "TERMINATION",
}


def _make_heartbeat(autopilot, base_mode, custom_mode, mav_type=mavutil.mavlink.MAV_TYPE_QUADROTOR):
    return mavutil.mavlink.MAVLink_heartbeat_message(
        mav_type,
        autopilot,
        base_mode,
        custom_mode,
        mavutil.mavlink.MAV_STATE_ACTIVE,
        3,
    )


def _make_high_latency2(autopilot, custom_mode, mav_type=mavutil.mavlink.MAV_TYPE_QUADROTOR):
    return mavutil.mavlink.MAVLink_high_latency2_message(
        0,
        mav_type,
        autopilot,
        custom_mode,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    )


class InterpretPX4ModeTest(unittest.TestCase):

    def test_offboard_decoded_correctly(self):
        # #793: pre-fix this returned "UNKNOWN" because PX4 v1.12+ stopped
        # setting MAV_MODE_FLAG_AUTO_ENABLED in base_mode for OFFBOARD.
        custom_mode = mavutil.PX4_CUSTOM_MAIN_MODE_OFFBOARD << 16
        self.assertEqual(mavutil.interpret_px4_mode(0, custom_mode), "OFFBOARD")

    def test_base_mode_ignored(self):
        # Locks in the post-fix contract that base_mode is no longer consulted.
        custom_mode = mavutil.PX4_CUSTOM_MAIN_MODE_OFFBOARD << 16
        self.assertEqual(mavutil.interpret_px4_mode(0x00, custom_mode), "OFFBOARD")
        self.assertEqual(mavutil.interpret_px4_mode(0xFF, custom_mode), "OFFBOARD")

    def test_px4_map_entries(self):
        expected_map_keys = set(EXPECTED_PX4_MODES.keys()) - DECODE_ONLY_PX4_MODES
        self.assertEqual(set(mavutil.px4_map.keys()), expected_map_keys)
        for name in DECODE_ONLY_PX4_MODES:
            self.assertNotIn(name, mavutil.px4_map)
        for name in expected_map_keys:
            expected_main, expected_sub = EXPECTED_PX4_MODES[name]
            with self.subTest(mode=name):
                base_mode, main_mode, sub_mode = mavutil.px4_map[name]
                self.assertTrue(base_mode & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
                self.assertEqual((main_mode, sub_mode), (expected_main, expected_sub))

    def test_interpret_px4_mode_all_modes(self):
        for name, (main_mode, sub_mode) in EXPECTED_PX4_MODES.items():
            with self.subTest(mode=name, main=main_mode, sub=sub_mode):
                custom_mode = (main_mode << 16) | (sub_mode << 24)
                self.assertEqual(mavutil.interpret_px4_mode(0, custom_mode), name)

    def test_interpret_px4_mode_unknown(self):
        unknown_pairs = [
            (0, 0),    # unset main mode
            (9, 0),    # reserved unused SIMPLE main mode
            (99, 0),   # unknown main mode
            (3, 3),    # unknown POSCTL sub-mode
            (3, 99),   # unknown POSCTL sub-mode
            (4, 0),    # unknown AUTO sub-mode
            (4, 21),   # unknown AUTO sub-mode
            (4, 99),   # unknown AUTO sub-mode
        ]
        for main_mode, sub_mode in unknown_pairs:
            with self.subTest(main=main_mode, sub=sub_mode):
                custom_mode = (main_mode << 16) | (sub_mode << 24)
                self.assertEqual(mavutil.interpret_px4_mode(0, custom_mode), "UNKNOWN")

    def test_mode_string_v10_px4_heartbeat(self):
        for name, (main_mode, sub_mode) in EXPECTED_PX4_MODES.items():
            with self.subTest(mode=name):
                custom_mode = (main_mode << 16) | (sub_mode << 24)
                msg = _make_heartbeat(mavutil.mavlink.MAV_AUTOPILOT_PX4, 0, custom_mode)
                self.assertEqual(mavutil.mode_string_v10(msg), name)

        unknown_msg = _make_heartbeat(mavutil.mavlink.MAV_AUTOPILOT_PX4, 0, 99 << 16)
        self.assertEqual(mavutil.mode_string_v10(unknown_msg), "UNKNOWN")

    def test_mode_string_v10_px4_high_latency2(self):
        for name, (main_mode, sub_mode) in EXPECTED_PX4_MODES.items():
            with self.subTest(mode=name):
                hl2_custom_mode = main_mode | (sub_mode << 8)
                msg = _make_high_latency2(mavutil.mavlink.MAV_AUTOPILOT_PX4, hl2_custom_mode)
                self.assertEqual(mavutil.mode_string_v10(msg), name)

        for unknown_hl2 in (0, 99, (3 | (99 << 8)), (4 | (99 << 8))):
            with self.subTest(custom_mode=unknown_hl2):
                msg = _make_high_latency2(mavutil.mavlink.MAV_AUTOPILOT_PX4, unknown_hl2)
                self.assertEqual(mavutil.mode_string_v10(msg), "Mode(%u)" % unknown_hl2)

    def test_mode_string_v10_ardupilot_unchanged(self):
        hb = _make_heartbeat(
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            3,  # Copter AUTO
        )
        self.assertEqual(mavutil.mode_string_v10(hb), "AUTO")

        hl2 = _make_high_latency2(mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 6)  # Copter RTL
        self.assertEqual(mavutil.mode_string_v10(hl2), "RTL")


if __name__ == '__main__':
    unittest.main()
