import csv
import io
import os
from pathlib import Path
import struct
import subprocess
import sys

import pytest

from pymavlink import mavutil


@pytest.mark.parametrize(
    ("options", "delimiter"),
    [
        ([], ","),
        (["--csv_sep=tab"], "\t"),
        (["--csv_sep=\t"], "\t"),
        (["--csv_sep=;"], ";"),
        (["--csv_sep=|"], "|"),
        (['--csv_sep="'], '"'),
        (["--csv_sep=\r"], "\r"),
        (["--csv_sep=\n"], "\n"),
    ],
    ids=["default", "tab-alias", "literal-tab", "semicolon", "pipe", "quote", "cr", "lf"],
)
def test_csv_separator(tmp_path, options, delimiter):
    log = tmp_path / "status.tlog"
    with log.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        for index in range(2):
            output.write(struct.pack(">Q", (1704069000 + index) * 1000000))
            writer.system_time_send(123456789 + index, 1000 + index)

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavlogdump.py"
    result = subprocess.run(
        [sys.executable, str(tool), "--format=csv", "--types=SYSTEM_TIME", *options, str(log)],
        check=True,
        capture_output=True,
    )

    rows = [
        ["timestamp", "SYSTEM_TIME.time_unix_usec", "SYSTEM_TIME.time_boot_ms"],
        ["1704069000.00000000", "123456789", "1000"],
        ["1704069001.00000000", "123456790", "1001"],
    ]
    expected = "".join(delimiter.join(row) + "\n" for row in rows)
    if delimiter in ('"', "\r", "\n"):
        expected = expected.replace("\n", os.linesep)
    assert result.stdout == expected.encode()


@pytest.mark.parametrize(
    ("options", "delimiter"),
    [
        ([], ","),
        (["--csv_sep=tab"], "\t"),
        (["--csv_sep=;"], ";"),
        (["--csv_sep=|"], "|"),
        (["--csv_sep=."], "."),
    ],
    ids=["default", "tab", "semicolon", "pipe", "period"],
)
def test_csv_round_trips_status_text(tmp_path, options, delimiter):
    messages = ["ready, steady", '"quoted"', "two\nlines", "left\tright",
                "carriage\rreturn", "left;right|1.0"]
    log = tmp_path / "status.tlog"
    with log.open("wb") as output:
        writer = mavutil.mavlink.MAVLink(output)
        for index, message in enumerate(messages):
            output.write(struct.pack(">Q", (1704069000 + index) * 1000000))
            writer.statustext_send(6, message.encode("ascii"))

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavlogdump.py"
    result = subprocess.run(
        [sys.executable, str(tool), "--format=csv", "--types=STATUSTEXT", *options, str(log)],
        check=True,
        capture_output=True,
    )

    with io.StringIO(result.stdout.decode("utf-8"), newline="") as output:
        rows = list(csv.DictReader(output, delimiter=delimiter))
    assert all(None not in row and None not in row.values() for row in rows)
    assert [row["STATUSTEXT.text"] for row in rows] == messages


def test_csv_round_trips_dataflash_message(tmp_path):
    log = tmp_path / "status.log"
    log.write_text(
        "FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns\n"
        "FMT, 129, 75, MSG, QZ, TimeUS,Message\n"
        "MSG, 1000000, one,two\n",
        encoding="utf-8",
    )

    tool = Path(__file__).resolve().parents[1] / "tools" / "mavlogdump.py"
    result = subprocess.run(
        [sys.executable, str(tool), "--format=csv", "--types=MSG", str(log)],
        check=True,
        capture_output=True,
        text=True,
    )

    assert list(csv.reader(io.StringIO(result.stdout))) == [
        ["timestamp", "TimeUS", "Message"],
        ["1.00000000", "1000000", "one,two"],
    ]
