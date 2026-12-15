"""DFReader_binary must not hang on a FMT declaring a Length below the 3-byte header (issue #1360)."""
import os
import struct
import subprocess
import sys

import pytest

READER = """
import sys
from pymavlink import DFReader
log = DFReader.DFReader_binary(sys.argv[1])
assert log.counts[0x81] == 0 and log.offsets[0x81] == [], (log.counts[0x81], log.offsets[0x81][:5])
while log.recv_msg() is not None:
    pass
"""


def fmt_record(mtype, length):
    return b"\xa3\x95\x80" + struct.pack("<BB4s16s64s", mtype, length, b"X\x00\x00\x00", b"\x00" * 16, b"\x00" * 64)


@pytest.mark.parametrize("fast_index", ["0", "1"])
@pytest.mark.parametrize("length", [0, 1, 2])
def test_fmt_length_below_header_does_not_hang(tmp_path, fast_index, length):
    path = tmp_path / "bad_fmt_len.bin"
    path.write_bytes(fmt_record(0x81, length) + b"\xa3\x95\x81\x00")
    env = dict(os.environ, PYMAVLINK_FAST_INDEX=fast_index)
    # run in a subprocess so a regression fails on the timeout instead of hanging the test run
    result = subprocess.run([sys.executable, "-c", READER, str(path)], env=env, cwd=str(tmp_path),
                            capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
