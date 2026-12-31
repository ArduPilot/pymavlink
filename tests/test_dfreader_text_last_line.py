"""DFReader_text must return the last message of a log which does not end in a newline."""
import pytest

from pymavlink import DFReader

LOG = "\n".join([
    "FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns",
    "FMT, 200, 20, MODE, QMBB, TimeUS,Mode,ModeNum,Rsn",
    "FMT, 201, 20, TEST, QH, TimeUS,Val",
    "MODE, 1000000, 0, 0, 1",
    "TEST, 2000000, 11",
    "TEST, 3000000, 22",
])


@pytest.fixture(params=["\n", "", "\n\n"], ids=["newline", "no_newline", "blank_line"])
def log(request, tmp_path):
    path = tmp_path / "test.log"
    path.write_bytes((LOG + request.param).encode())
    with DFReader.DFReader_text(str(path)) as reader:
        yield reader


def read_values(read):
    values = []
    while True:
        m = read()
        if m is None:
            return values
        if m.get_type() == "TEST":
            values.append(m.Val)


def test_recv_msg_returns_every_message_once(log):
    assert read_values(log.recv_msg) == [11, 22]
    assert log.percent <= 100
    assert log.recv_msg() is None


def test_recv_match_returns_last_message(log):
    assert read_values(lambda: log.recv_match(type="TEST")) == [11, 22]


def test_last_timestamp(log):
    assert log.last_timestamp() == 3.0


def test_flightmode_list_ends_at_last_message(log):
    modes = log.flightmode_list()
    assert len(modes) == 1
    assert modes[0][1:] == (1.0, 3.0)


HEADER = "\n".join([
    "FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns",
    "FMT, 200, 20, MODE, QMBB, TimeUS,Mode,ModeNum,Rsn",
    "FMT, 201, 20, TEST, QH, TimeUS,Val",
    "FMT, 202, 31, PARM, QNf, TimeUS,Name,Value",
    "FMT, 203, 20, MULT, Qbd, TimeUS,Id,Mult",
    "FMT, 204, 20, FMTU, QBNN, TimeUS,FmtType,UnitIds,MultIds",
    "FMT, 205, 20, TXT, QZ, TimeUS,Text",
    "MODE, 1000000, 0, 0, 1",
    "TEST, 1500000, 11",
    "",
])


def open_log(tmp_path, last_line):
    path = tmp_path / "test.log"
    path.write_bytes(HEADER.encode() + last_line)
    return DFReader.DFReader_text(str(path))


@pytest.mark.parametrize("last_line", [
    b"PARM, 2000000, TRIM, -",
    b"MULT, 2000000, 45, -",
    b"FMTU, 2000000, -",
    b"FMTU, 2000000, -, s-, F-",
    b"TEST, 2000000, -",
    b"TEST, 2000000",
    b"TXT, 2000000, \xc3",
    b"TE",
])
def test_unusable_last_line_is_ignored(tmp_path, last_line):
    with open_log(tmp_path, last_line) as log:
        assert read_values(log.recv_msg) == [11]
        assert log.percent == 100
        assert log.params == {}
        assert log.last_timestamp() == 1.5


@pytest.mark.parametrize("line", [
    b"PARM, 2000000, TRIM, -5.25",
    b"MULT, 2000000, 45, 0.001",
    b"FMTU, 2000000, 201, s-, F-",
    b"MODE, 2000000, 5, 5, 1",
    b"TEST, 2000000, 22",
    "TXT, 2000000, \u00e9".encode("utf-8"),
])
def test_log_cut_at_any_byte_is_readable(tmp_path, line):
    for length in range(1, len(line) + 1):
        with open_log(tmp_path, line[:length]) as log:
            timestamps = []
            while True:
                m = log.recv_msg()
                if m is None:
                    break
                m.to_dict()
                timestamps.append(m._timestamp)
            assert log.last_timestamp() == timestamps[-1]
            log.rewind()
            assert log.flightmode_list()[-1][2] == timestamps[-1]


def test_short_last_line_is_indexed(tmp_path):
    # 16 bytes or less
    with open_log(tmp_path, b"TEST, 2000000, 2") as log:
        assert read_values(lambda: log.recv_match(type="TEST")) == [11, 2]
        assert log.last_timestamp() == 2.0
        assert log.flightmode_list()[0][1:] == (1.0, 2.0)


def test_condition_does_not_see_last_line_early(tmp_path):
    # a good GPS time means that the whole log isn't read when it is opened
    lines = b"\n".join([
        b"FMT, 206, 20, GPS, QBIHBff, TimeUS,Status,GMS,GWk,NSats,Lat,Lng",
        b"GPS, 1600000, 3, 100000, 2200, 10, 1, 1",
        b"MODE, 1700000, 5, 5, 1",
        b"TEST, 2000000, 22",
    ])
    found = []
    for end in b"", b"\n":
        with open_log(tmp_path, lines + end) as log:
            assert log.messages["TEST"].Val == 11
            found.append(log.recv_match(type="MODE", condition="TEST.Val>20"))
    assert found == [None, None]


@pytest.mark.parametrize("before", [
    b"\n",
    b"FMT, 206, 20, MSG, QZ, TimeUS,Message\nMSG, 1600000, \n",
], ids=["blank_line", "empty_msg"])
def test_line_before_truncated_line(tmp_path, before):
    with open_log(tmp_path, before + b"PARM, 2000000, TRIM, -") as log:
        assert read_values(log.recv_msg) == [11]
        assert log.params == {}


def test_truncated_fmtu_is_ignored(tmp_path):
    lines = b"\n".join([
        b"FMT, 206, 20, UNIT, QbZ, TimeUS,Id,Label",
        b"UNIT, 1600000, 115, s",
        b"UNIT, 1600000, 109, m",
        b"MULT, 1600000, 70, 0.000001",
        b"MULT, 1600000, 66, 0.01",
        b"FMTU, 1700000, 201, sm, FB",
        b"FMTU, 2000000, 201, sm, F",
    ])
    with open_log(tmp_path, lines) as log:
        assert read_values(log.recv_msg) == [11]
        assert log.formats["TEST"].units[1] == "cm"


def test_truncated_parm_default_does_not_set_param(tmp_path):
    lines = b"FMT, 202, 35, PARM, QNff, TimeUS,Name,Value,Default\nPARM, 2000000, TRIM, 42, -"
    with open_log(tmp_path, lines) as log:
        assert read_values(log.recv_msg) == [11]
        assert log.params == {}


@pytest.mark.parametrize("columns", [b"TimeUS", b"TimeUS,V"])
def test_truncated_fmt_does_not_redefine_type(tmp_path, columns):
    with open_log(tmp_path, b"FMT, 201, 20, TEST, QH, " + columns) as log:
        assert read_values(lambda: log.recv_match(type="TEST")) == [11]


def test_truncated_parm_fmt_after_parm(tmp_path):
    lines = b"PARM, 1600000, TRIM, 1\nFMT, 202, 31, PARM, QNf, TimeUS,Name,V"
    with open_log(tmp_path, lines) as log:
        assert log.params == {"TRIM": 1.0}


def test_one_letter_type_with_multibyte_text(tmp_path):
    lines = "FMT, 206, 20, T, Z, Text\nT, \u00e9".encode("utf-8")
    with open_log(tmp_path, lines) as log:
        assert log.recv_match(type="T").Text == "\u00e9"


def test_last_two_lines_are_short(tmp_path):
    path = tmp_path / "test.log"
    path.write_bytes(b"FMT, 201, 20, T, BB, A,B\nT, 1, 2\nT, 3, 4")
    with DFReader.DFReader_text(str(path)) as log:
        assert log.counts["T"] == 2
        assert log.recv_match(type="T").B == 2
        assert log.recv_match(type="T").B == 4
        assert log.recv_match(type="T") is None


def test_last_timestamp_ignores_blank_line(tmp_path):
    with open_log(tmp_path, b"\nPARM, 2000000, TRIM, -") as log:
        assert log.last_timestamp() == 1.5
