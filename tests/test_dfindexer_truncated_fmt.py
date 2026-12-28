"""DFReader_binary must not over-read or crash on a truncated trailing FMT record."""
import json
import os
import struct
import subprocess
import sys

import pytest

READER = """
import sys
from pymavlink import DFReader, dfindexer
log = DFReader.DFReader_binary(sys.argv[1])
expected_fmt_count = int(sys.argv[2])
if sys.argv[3] == "1" and dfindexer.available:
    assert log.counts[0x80] == expected_fmt_count, (log.counts[0x80], expected_fmt_count)
fmt_msgs = []
while True:
    m = log.recv_msg()
    if m is None:
        break
    if m.get_type() == "FMT":
        fmt_msgs.append(m)
assert len(fmt_msgs) == expected_fmt_count, (len(fmt_msgs), expected_fmt_count)
"""

SLICE_CHECK = """
import json
import sys
from pymavlink import dfindexer
if not dfindexer.available:
    sys.exit(77)
raw = bytes.fromhex(sys.argv[1])
slice_end = int(sys.argv[2])
expected = json.loads(sys.argv[3])
# Put a non-zero length byte right past the slice end so an over-read
# returns a bogus FMT offset instead of stopping on zero-padded mmap space.
offsets = dfindexer.build_offsets(memoryview(raw)[:slice_end], 0x80, 89, 3, 4, 0xA3, 0x95)
assert offsets[0x80] == expected, (offsets[0x80], expected)
"""


def fmt_record(mtype, length):
    return b"\xa3\x95\x80" + struct.pack("<BB4s16s64s", mtype, length, b"X\x00\x00\x00", b"\x00" * 16, b"\x00" * 64)


@pytest.mark.parametrize("fast_index", ["0", "1"])
@pytest.mark.parametrize(
    "payload,expected_fmt_count",
    [
        (b"\xa3\x95\x80\x05", 0),
        (b"\xa3\x95\x80\x81\x10", 0),
        (fmt_record(0x81, 10) + b"\xa3\x95\x80\x05", 1),
    ],
)
def test_truncated_fmt_does_not_overread(tmp_path, fast_index, payload, expected_fmt_count):
    path = tmp_path / "truncated_fmt.bin"
    path.write_bytes(payload)
    env = dict(os.environ, PYMAVLINK_FAST_INDEX=fast_index)
    result = subprocess.run(
        [sys.executable, "-c", READER, str(path), str(expected_fmt_count), fast_index],
        env=env,
        cwd=str(tmp_path),
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize(
    "raw,slice_end,expected_fmt_offsets",
    [
        (b"\xa3\x95\x80\x05\x10", 4, []),
        (fmt_record(0x81, 10) + b"\xa3\x95\x80\x05\x10", 89 + 4, [0]),
    ],
)
def test_build_offsets_truncated_fmt_does_not_overread_slice(tmp_path, raw, slice_end, expected_fmt_offsets):
    # Run from tmp_path so Python imports the installed package with the built
    # dfindexer extension rather than the unbuilt source tree.
    result = subprocess.run(
        [sys.executable, "-c", SLICE_CHECK, raw.hex(), str(slice_end), json.dumps(expected_fmt_offsets)],
        cwd=str(tmp_path),
        capture_output=True,
        text=True,
        timeout=60,
    )
    if result.returncode == 77:
        pytest.skip("dfindexer C extension is not built")
    assert result.returncode == 0, result.stderr
