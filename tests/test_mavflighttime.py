from pathlib import Path
import struct
import subprocess
import sys

from pymavlink import mavutil


def _write_gps_tlog(path, start_ts, duration_s):
    with path.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        # In air (vel=500 cm/s = 5.0 m/s > default 3.0 m/s threshold)
        output.write(struct.pack(">Q", start_ts * 1000000))
        writer.gps_raw_int_send(
            0, 3, 10000000, 20000000, 1000, 0, 0, 500, 0, 8
        )
        # On ground after duration_s seconds
        output.write(struct.pack(">Q", (start_ts + duration_s) * 1000000))
        writer.gps_raw_int_send(
            duration_s * 1000000, 3, 10001000, 20000000, 1000, 0, 0, 0, 0, 8
        )


def test_mavflighttime_glob_pattern(tmp_path):
    '''flight_time() must open the matched logfile, not the raw glob pattern.'''
    log1 = tmp_path / "flight1.tlog"
    log2 = tmp_path / "flight2.tlog"
    _write_gps_tlog(log1, 1704069000, 10)
    _write_gps_tlog(log2, 1704069100, 15)

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavflighttime.py"
    result = subprocess.run(
        [sys.executable, str(tool), str(tmp_path / "*.tlog")],
        check=True,
        capture_output=True,
        text=True,
    )

    assert f"Processing log {log1}" in result.stdout
    assert f"Processing log {log2}" in result.stdout
    assert "Total time in air: 0:25" in result.stdout
