"""A malformed text DataFlash log must be skipped over, not abort the read."""

from pymavlink.DFReader import DFReader_text

# A minimal but complete text log: the bootstrap FMT, the metadata formats,
# one data format, and the UNIT/MULT/FMTU rows that label it as centimetres.
HEADER = [
    "FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns",
    "FMT, 129, 12, UNIT, QBZ, TimeUS,Id,Label",
    "FMT, 130, 12, MULT, QBd, TimeUS,Id,Mult",
    "FMT, 131, 15, FMTU, QBNN, TimeUS,FmtType,UnitIds,MultIds",
    "FMT, 132, 20, POS, Qff, TimeUS,X,Y",
    "UNIT, 100, 115, s",
    "UNIT, 101, 109, m",
    "MULT, 102, 66, 0.01",
    "FMTU, 104, 132, smm, ?BB",
]

GOOD_ROW = "POS, 1000, 1.0, 2.0"

# int() of a non-numeric Type
BAD_FMT = "FMT, xyz, 20, BAD, Qff, TimeUS,X,Y"
# DFFormat: unsupported format char
BAD_FMT_CHAR = "FMT, 133, 20, BAD2, Q!f, TimeUS,X,Y"
# MultIds shorter than the format: set_mult_ids raises part way through
BAD_FMTU = "FMTU, 105, 132, smm, ?"
# chr() of an out-of-range Id
BAD_UNIT = "UNIT, 106, 1234567, x"
# Mult is not a number
BAD_MULT = "MULT, 107, 67, not-a-number"


def write_log(tmp_path, lines):
    path = tmp_path / "test.log"
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def read_all(path):
    reader = DFReader_text(path)
    messages = []
    while True:
        m = reader.recv_msg()
        if m is None:
            break
        messages.append(m)
    return reader, messages


def test_valid_log_is_unaffected(tmp_path, capsys):
    reader, messages = read_all(write_log(tmp_path, HEADER + [GOOD_ROW]))
    assert reader.formats["POS"].units == ["s", "cm", "cm"]
    positions = [m for m in messages if m.get_type() == "POS"]
    assert len(positions) == 1
    assert positions[0].X == 1.0
    # a valid log must stay quiet
    assert capsys.readouterr().err == ""


def test_malformed_fmt_is_skipped_and_reported(tmp_path, capsys):
    reader, messages = read_all(write_log(tmp_path, HEADER + [BAD_FMT, GOOD_ROW]))
    # the record after the damaged line is still delivered
    assert [m.get_type() for m in messages].count("POS") == 1
    # and the user is told why the BAD type is missing
    err = capsys.readouterr().err
    assert "Skipped malformed line" in err
    assert "BAD" not in reader.formats


def test_unsupported_format_char_is_skipped(tmp_path, capsys):
    reader, messages = read_all(write_log(tmp_path, HEADER + [BAD_FMT_CHAR, GOOD_ROW]))
    assert [m.get_type() for m in messages].count("POS") == 1
    assert "Skipped malformed line" in capsys.readouterr().err
    assert "BAD2" not in reader.formats


def test_long_damaged_section_does_not_exhaust_the_stack(tmp_path, capsys):
    # 1500 consecutive bad rows: more than the default recursion limit
    lines = HEADER + [BAD_FMT] * 1500 + [GOOD_ROW]
    reader, messages = read_all(write_log(tmp_path, lines))
    assert [m.get_type() for m in messages].count("POS") == 1
    # and the report stays readable instead of one line per bad row
    err = capsys.readouterr().err.splitlines()
    assert len(err) <= DFReader_text.MAX_REPORTED_SKIPS + 1
    assert "Further malformed lines" in err[-1]


def test_malformed_fmtu_does_not_relabel_the_format(tmp_path, capsys):
    # a valid FMTU already set cm; the malformed one must not half-apply
    lines = HEADER + [BAD_FMTU, GOOD_ROW]
    reader, messages = read_all(write_log(tmp_path, lines))
    assert reader.formats["POS"].units == ["s", "cm", "cm"]
    # and the malformed row is not handed to callers: only the valid FMTU
    # from the header comes through
    assert [m.get_type() for m in messages].count("FMTU") == 1
    assert [m.get_type() for m in messages].count("POS") == 1
    assert "Skipped malformed line" in capsys.readouterr().err


def test_malformed_unit_row_is_skipped(tmp_path, capsys):
    reader, messages = read_all(write_log(tmp_path, HEADER + [BAD_UNIT, GOOD_ROW]))
    unit_ids = [m.Id for m in messages if m.get_type() == "UNIT"]
    assert 1234567 not in unit_ids
    assert [m.get_type() for m in messages].count("POS") == 1
    assert "Skipped malformed line" in capsys.readouterr().err


def test_malformed_mult_row_is_skipped(tmp_path, capsys):
    reader, messages = read_all(write_log(tmp_path, HEADER + [BAD_MULT, GOOD_ROW]))
    assert [m.get_type() for m in messages].count("POS") == 1
    capsys.readouterr()


def test_undecodable_line_is_skipped(tmp_path, capsys):
    # a log can carry corrupt bytes; that is not a reason to abort the read
    path = tmp_path / "bytes.log"
    path.write_bytes(("\n".join(HEADER) + "\n").encode()
                     + b"POS, 1000, \xff\xfe, 2.0\n"
                     + (GOOD_ROW + "\n").encode())
    reader, messages = read_all(str(path))
    assert [m.get_type() for m in messages].count("POS") == 1
    assert "Skipped malformed line" in capsys.readouterr().err
