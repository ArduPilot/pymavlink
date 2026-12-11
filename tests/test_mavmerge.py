"""Regression test for merging two tlogs with tools/mavmerge.py."""
from pathlib import Path
import struct
import subprocess
import sys

import pytest

from pymavlink import mavutil


def write_tlog(path, times):
    with path.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        for seconds in times:
            output.write(struct.pack(">Q", (1704069000 + seconds) * 1000000))
            # time_boot_ms carries the log time so the merged order can be read back
            writer.system_time_send(0, seconds)


def read_tlog(path):
    times = []
    with mavutil.mavlink_connection(str(path)) as mlog:
        while True:
            message = mlog.recv_match()
            if message is None:
                return times
            times.append(message.time_boot_ms)


@pytest.mark.parametrize(
    ("times1", "times2"),
    [
        ([1, 3, 5, 7], [2, 4, 6, 8]),
        ([10, 11], [1, 2, 3]),
    ],
    ids=["interleaved", "second-log-earlier"],
)
def test_merge_keeps_every_message_in_time_order(tmp_path, times1, times2):
    log1 = tmp_path / "one.tlog"
    log2 = tmp_path / "two.tlog"
    merged = tmp_path / "merged.tlog"
    write_tlog(log1, times1)
    write_tlog(log2, times2)

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavmerge.py"
    subprocess.run(
        [sys.executable, str(tool), "--quiet", "--output", str(merged), str(log1), str(log2)],
        check=True,
    )

    assert read_tlog(merged) == sorted(times1 + times2)
