from pathlib import Path
import subprocess
import sys

import pytest

from pymavlink import mavutil


def _run_mavsigloss(log, *options):
    tool = Path(__file__).resolve().parents[1] / "tools" / "mavsigloss.py"
    result = subprocess.run(
        [sys.executable, str(tool), *options, str(log)],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout


@pytest.mark.parametrize("start", [0, 10_000_000])
def test_mavsigloss_first_gap(tmp_path, start):
    log = tmp_path / "vision.mavlink"
    with log.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        for usec in (start, start + 2_000_000, start + 5_000_000):
            writer.vision_position_estimate_send(usec, 0, 0, 0, 0, 0, 0)

    output = _run_mavsigloss(log, "--no-timestamps")
    assert "Sig lost for 2.0s" in output
    assert "Sig lost for 3.0s" in output
    assert output.count("Sig lost for") == 2


def test_mavsigloss_untimed_format_records(tmp_path):
    log = tmp_path / "dataflash.log"
    log.write_text(
        "FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns\n"
        "FMT, 200, 13, TEST, QH, TimeUS,Val\n"
        "TEST, 20000000, 1\n"
        "TEST, 22000000, 2\n"
    )

    output = _run_mavsigloss(log)
    assert "Sig lost for 2.0s" in output
    assert output.count("Sig lost for") == 1
