"""recv_match() of DFReader must carry on from the current position when the message types change."""
import struct

import pytest

from pymavlink import DFReader

COUNT = 5
FORMATS = [
    (128, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"),
    (1, 15, "AAA", "QI", "TimeUS,Val"),
    (2, 15, "BBB", "QI", "TimeUS,Val"),
]


def text_log():
    lines = ["FMT, %u, %u, %s, %s, %s" % fmt for fmt in FORMATS]
    for i in range(COUNT):
        lines.append("AAA, %u, %u" % (1000 * i, i))
        lines.append("BBB, %u, %u" % (1000 * i + 500, 100 + i))
    return "\n".join(lines).encode() + b"\n"


def binary_log():
    data = b""
    for mtype, length, name, fmt, columns in FORMATS:
        data += struct.pack("<BBBBB4s16s64s", 0xA3, 0x95, 128, mtype, length,
                            name.encode(), fmt.encode(), columns.encode())
    for i in range(COUNT):
        data += struct.pack("<BBBQI", 0xA3, 0x95, 1, 1000 * i, i)
        data += struct.pack("<BBBQI", 0xA3, 0x95, 2, 1000 * i + 500, 100 + i)
    return data


@pytest.fixture(params=["text", "binary"])
def log(request, tmp_path):
    path = tmp_path / "test.log"
    if request.param == "text":
        path.write_bytes(text_log())
        reader = DFReader.DFReader_text(str(path))
    else:
        path.write_bytes(binary_log())
        reader = DFReader.DFReader_binary(str(path))
    with reader:
        yield reader


def read_values(log, **kwargs):
    values = []
    while True:
        m = log.recv_match(**kwargs)
        if m is None:
            return values
        values.append(m.Val)


@pytest.mark.parametrize("strict", [False, True])
def test_other_type(log, strict):
    assert log.recv_match(type="AAA", strict=strict).Val == 0
    assert log.recv_match(type="AAA", strict=strict).Val == 1
    # the first BBB is before the current position
    assert log.recv_match(type="BBB", strict=strict).Val == 101
    assert log.recv_match(type="AAA", strict=strict).Val == 2
    assert read_values(log, type=["AAA", "BBB"], strict=strict) == [102, 3, 103, 4, 104]


def test_same_type_is_read_once(log):
    assert read_values(log, type="AAA") == [0, 1, 2, 3, 4]
    assert log.recv_match(type="AAA") is None


def test_rewind(log):
    assert log.recv_match(type="AAA").Val == 0
    assert log.recv_match(type="BBB").Val == 100
    log.rewind()
    assert read_values(log, type="BBB") == [100, 101, 102, 103, 104]
