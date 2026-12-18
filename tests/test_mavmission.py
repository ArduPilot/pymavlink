from pathlib import Path
import struct
import subprocess
import sys

from pymavlink import mavutil


def test_mission_item_int_keeps_plain_xy(tmp_path):
    '''x/y of a MISSION_ITEM_INT are scaled from 1e7 only for commands
    with a location and for DO_SET_ACTUATOR; other commands keep their
    plain values'''
    mavlink = mavutil.mavlink
    items = [
        (mavlink.MAV_FRAME_GLOBAL, mavlink.MAV_CMD_NAV_WAYPOINT,
         -353632617, 1491652299, 584),
        (mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavlink.MAV_CMD_NAV_WAYPOINT,
         -353621474, 1491650001, 20),
        # Rover guided target, stored as a location by ArduPilot although
        # the command is not marked hasLocation
        (mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavlink.MAV_CMD_NAV_GUIDED_ENABLE,
         390000000, 1040000000, 0),
        # actuator 5/6, which MISSION_ITEM_INT carries scaled by 1e7
        (mavlink.MAV_FRAME_MISSION, 187,  # MAV_CMD_DO_SET_ACTUATOR
         5000000, -2500000, 0),
        # shooting command and command identity in param5/param6
        (mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavlink.MAV_CMD_DO_DIGICAM_CONTROL,
         1, 5, 0),
    ]
    log = tmp_path / "mission.tlog"
    with log.open("wb") as output:
        writer = mavlink.MAVLink(output)
        for seq, (frame, command, x, y, z) in enumerate(items):
            output.write(struct.pack(">Q", (1704069000 + seq) * 1000000))
            writer.mission_item_int_send(1, 1, seq, frame, command, 0, 1,
                                         0, 0, 0, 0, x, y, z)

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavmission.py"
    mission = tmp_path / "mission.txt"
    subprocess.run([sys.executable, str(tool), "--output", str(mission), str(log)],
                   check=True, capture_output=True)

    lines = mission.read_text().splitlines()
    assert lines[0] == "QGC WPL 110"
    assert [[float(v) for v in line.split("\t")[8:11]] for line in lines[1:]] == [
        [-35.363262, 149.16523, 584.0],
        [-35.362147, 149.165, 20.0],
        [39.0, 104.0, 0.0],
        [0.5, -0.25, 0.0],
        [1.0, 5.0, 0.0],
    ]
