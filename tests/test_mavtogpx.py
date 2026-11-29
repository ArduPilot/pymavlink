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
