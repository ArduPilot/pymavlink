import os
from pathlib import Path
import struct
import subprocess
import sys

from pymavlink.dialects.v20 import ardupilotmega as mavlink


def _run_mavmsgstats(log):
    tool = Path(__file__).resolve().parents[1] / "tools" / "mavmsgstats.py"
    result = subprocess.run(
        [sys.executable, str(tool), str(log)],
        env=dict(os.environ, MAVLINK_DIALECT="ardupilotmega"),
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout


def _write_tlog(path, messages):
    '''write messages to a tlog, and return the payload size of each type'''
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    sizes = {}
    with path.open("wb") as output:
        for (i, m) in enumerate(messages):
            buf = m.pack(mav)
            output.write(struct.pack(">Q", 1700000000000000 + i) + buf)
            sizes[m.get_type()] = sizes.get(m.get_type(), 0) + buf[1]
    return sizes


def test_mavmsgstats_tlog_trimmed_messages(tmp_path):
    messages = [
        mavlink.MAVLink_attitude_message(0, 0, 0, 0, 0, 0, 0),
        mavlink.MAVLink_pid_tuning_message(1, 0, 0, 0, 0, 0, 0),
    ]
    for _ in range(3):
        messages.append(mavlink.MAVLink_attitude_message(1, 1, 1, 1, 1, 1, 1))
        messages.append(mavlink.MAVLink_pid_tuning_message(1, 1, 1, 1, 1, 1, 1, 1, 1))

    log = tmp_path / "test.tlog"
    sizes = _write_tlog(log, messages)
    total = sum(sizes.values())
    attitude = 100.0 * sizes["ATTITUDE"] / total
    pid = 100.0 * sizes["PID_TUNING"] / total

    lines = _run_mavmsgstats(log).splitlines()
    assert "Total size: %u" % total in lines
    assert "ATTITUDE %.2f%%" % attitude in lines
    assert "PID_TUNING %.2f%%" % pid in lines
    assert "@TUNING %.2f%%" % pid in lines
    assert "@OTHER %.2f%%" % attitude in lines
