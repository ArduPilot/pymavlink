import os
from pathlib import Path
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

from pymavlink import mavutil


# Windows Python does not expose tzset. Emulate localtime for the fixed-offset
# POSIX zones used below so the CLI sees the same local dates on Windows.
RUN_TOOL = """
import os
import runpy
import sys
import time

if hasattr(time, "tzset"):
    time.tzset()
else:
    offset = {"UTC0": 0, "EST5": -18000, "JST-9": 32400, "IST-5:30": 19800}[os.environ["TZ"]]
    time.localtime = lambda timestamp=None: time.gmtime((time.time() if timestamp is None else timestamp) + offset)

sys.argv = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")
"""


@pytest.mark.parametrize("zone", ["UTC0", "EST5", "JST-9", "IST-5:30"])
def test_gpx_timestamps_are_utc(tmp_path, zone):
    log = tmp_path / "track.tlog"
    with log.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        for seconds in (1704069000, 1704151800):
            output.write(struct.pack(">Q", seconds * 1000000))
            writer.gps_raw_int_send(0, 3, 10000000, 20000000, 1000, 0, 0, 0, 0, 8)

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavtogpx.py"
    subprocess.run(
        [sys.executable, "-c", RUN_TOOL, str(tool), str(log)],
        env={**os.environ, "TZ": zone},
        check=True,
        capture_output=True,
    )

    tree = ET.parse(log.with_suffix(".tlog.gpx"))
    assert [point.text for point in tree.findall(".//{*}trkpt/{*}time")] == [
        "2024-01-01T00:30:00Z",
        "2024-01-01T23:30:00Z",
    ]


def test_gpx_preserves_positions_with_one_zero_coordinate(tmp_path):
    log = tmp_path / "track.tlog"
    positions = [
        (0, 29, 3),
        (51, 0, 3),
        (1, 2, 3),
        (0, 0, 3),
        (1, 2, 1),
    ]
    with log.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        for timestamp, (lat, lon, fix_type) in enumerate(positions, 1704069000):
            output.write(struct.pack(">Q", timestamp * 1000000))
            writer.gps_raw_int_send(
                0, fix_type, lat * 10**7, lon * 10**7, 1000, 0, 0, 0, 0, 8
            )

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavtogpx.py"
    subprocess.run([sys.executable, str(tool), str(log)], check=True, capture_output=True)

    tree = ET.parse(log.with_suffix(".tlog.gpx"))
    assert [
        (float(point.attrib["lat"]), float(point.attrib["lon"]))
        for point in tree.findall(".//{*}trkpt")
    ] == [(0.0, 29.0), (51.0, 0.0), (1.0, 2.0)]


@pytest.mark.parametrize("with_gps", [True, False], ids=["mixed-gps-pos", "pos-only"])
def test_gpx_uses_pos_timestamp_without_reusing_gps_motion(tmp_path, with_gps):
    log = tmp_path / "track.log"
    records = ["FMT, 131, 31, POS, QLLfff, TimeUS,Lat,Lng,Alt,RelHomeAlt,RelOriginAlt"]
    if with_gps:
        records.extend([
            "FMT, 132, 38, GPS, QBIHLLfff, TimeUS,Status,GMS,GWk,Lat,Lng,Alt,Spd,GCrs",
            "GPS, 1000000, 3, 1000, 2300, 10.0, 20.0, 100.0, 2.0, 90.0",
        ])
    records.append("POS, 2000000, 11.0, 21.0, 101.0, 1.0, 1.0")
    log.write_text("\n".join(records) + "\n", encoding="ascii")

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavtogpx.py"
    options = [] if with_gps else ["--nofixcheck"]
    subprocess.run(
        [sys.executable, str(tool), *options, str(log)], check=True, capture_output=True
    )

    points = ET.parse(log.with_suffix(".log.gpx")).findall(".//{*}trkpt")
    assert len(points) == (2 if with_gps else 1)
    if with_gps:
        gps = points[0]
        assert gps.findtext("{*}time") == "2024-02-03T23:59:43Z"
        assert float(gps.findtext("{*}course")) == 90.0
        assert float(gps.findtext("{*}speed")) == 2.0
    pos = points[-1]
    assert pos.attrib == {"lat": "11.0", "lon": "21.0"}
    assert pos.findtext("{*}time") == (
        "2024-02-03T23:59:44Z" if with_gps else "1970-01-01T00:00:02Z"
    )
    assert pos.find("{*}course") is None
    assert pos.find("{*}speed") is None


def test_gpx_omits_unknown_course_and_speed(tmp_path):
    log = tmp_path / "track.tlog"
    with log.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        # UINT16_MAX vel/cog/hdg mean unknown, not 655.35 m/s or degrees.
        output.write(struct.pack(">Q", 1704069000 * 1000000))
        writer.gps_raw_int_send(0, 3, 10000000, 20000000, 1000, 0, 0, 65535, 65535, 8)
        output.write(struct.pack(">Q", 1704069001 * 1000000))
        writer.global_position_int_send(0, 11000000, 21000000, 1100, 100, 100, 0, 0, 65535)
        # Known values, including zero speed, are still written.
        output.write(struct.pack(">Q", 1704069002 * 1000000))
        writer.gps_raw_int_send(0, 3, 12000000, 22000000, 1200, 0, 0, 0, 9000, 8)

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavtogpx.py"
    subprocess.run([sys.executable, str(tool), str(log)], check=True, capture_output=True)

    points = ET.parse(log.with_suffix(".tlog.gpx")).findall(".//{*}trkpt")
    assert len(points) == 3
    assert points[0].find("{*}course") is None
    assert points[0].find("{*}speed") is None
    assert points[1].find("{*}course") is None
    assert float(points[1].findtext("{*}speed")) == 1.0
    assert float(points[2].findtext("{*}course")) == 90.0
    assert float(points[2].findtext("{*}speed")) == 0.0
