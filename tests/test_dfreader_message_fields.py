"""Check the values and types DFMessage gives for its fields."""

import array
import copy
import math
import struct

import pytest

from pymavlink import DFReader

# format character: (packed value, value read from a binary log)
BINARY_FIELDS = {
    "a": (struct.pack("<32h", *range(32)), array.array("h", range(32))),
    "b": (-5, -5),
    "B": (200, 200),
    "g": (1.5, 1.5),
    "h": (-300, -300),
    "H": (60000, 60000),
    "i": (-70000, -70000),
    "I": (4000000000, 4000000000),
    "f": (0.25, 0.25),
    "n": (b"ab\0c", "ab"),
    "N": (b"name", "name"),
    "Z": (b"caf\xc3\xa9", "caf\u00e9"),
    "c": (-150, -1.5),
    "C": (150, 1.5),
    "e": (-150, -1.5),
    "E": (150, 1.5),
    "L": (-353632620, -35.363262),
    "d": (0.1, 0.1),
    "M": (3, 3),
    "q": (-2**40, -2**40),
    "Q": (2**63, 2**63),
}


def make_message(fmt_chars, elements, apply_multiplier=True, name="TEST"):
    columns = ",".join("F%u" % i for i in range(len(fmt_chars)))
    fmt = DFReader.DFFormat(1, name, 0, fmt_chars, columns)
    return DFReader.DFMessage(fmt, list(elements), apply_multiplier, None)


def make_binary_message(fmt_char, value, **kwargs):
    layout = "<" + DFReader.FORMAT_TO_STRUCT[fmt_char][0]
    (element,) = struct.unpack(layout, struct.pack(layout, value))
    if fmt_char == "a":
        element = array.array("h", element)
    return make_message(fmt_char, [element], **kwargs)


def test_all_format_characters_are_covered():
    assert set(BINARY_FIELDS) == set(DFReader.FORMAT_TO_STRUCT)


@pytest.mark.parametrize("fmt_char", sorted(BINARY_FIELDS))
def test_binary_value_and_type(fmt_char):
    packed, expected = BINARY_FIELDS[fmt_char]
    m = make_binary_message(fmt_char, packed)
    assert m.F0 == expected
    assert type(m.F0) is type(expected)
    assert m.to_dict() == {"mavpackettype": "TEST", "F0": expected}


@pytest.mark.parametrize("fmt_char", "cCeEL")
def test_multiplier_not_applied(fmt_char):
    m = make_binary_message(fmt_char, 150, apply_multiplier=False)
    assert m.F0 == 150.0
    assert type(m.F0) is float


def test_text_elements_are_converted():
    m = make_message("BfcZM", ["7", "1.5", "2.25", "a\0b", "AUTO"], apply_multiplier=False)
    values = [m.F0, m.F1, m.F2, m.F3, m.F4]
    assert values == [7, 1.5, 2.25, "a", "AUTO"]
    assert [type(v) for v in values] == [int, float, float, str, str]


def test_nan_is_kept():
    m = make_binary_message("f", float("nan"))
    assert math.isnan(m.F0)
    assert type(m.F0) is float


def test_invalid_utf8_falls_back_to_latin1():
    assert make_binary_message("n", b"\xff\0ab").F0 == "\u00ff"


def test_file_contents_stay_bytes():
    assert make_binary_message("Z", b"\xff\0\x01", name="FILE").F0 == b"\xff\0\x01" + bytes(61)


def test_written_fields_read_back():
    m = make_message("Bfc", [1, 2.0, 300])
    m.F0 = 2.75     # converted to the type of the field when read
    m.F1 = 4
    m.F2 = 1.25
    assert (m.F0, m.F1, m.F2) == (2, 4.0, 1.25)
    assert [type(v) for v in (m.F0, m.F1, m.F2)] == [int, float, float]


def test_format_changes_apply_to_existing_messages():
    m = make_message("B", [5])
    assert m.F0 == 5
    m.fmt.msg_mults[0] = 0.1
    assert m.F0 == pytest.approx(0.5)
    m.fmt.msg_mults[0] = None
    m.fmt.msg_types[0] = float
    assert type(m.F0) is float


def test_missing_fields():
    m = make_message("B", [5])
    with pytest.raises(AttributeError):
        m.Missing
    assert getattr(m, "Missing", None) is None
    assert not hasattr(m, "missing")


def test_copy_has_own_attributes():
    m = make_message("B", [5])
    m._timestamp = 1.0
    c = copy.copy(m)
    c._timestamp = 2.0
    assert (m._timestamp, c._timestamp, c.F0) == (1.0, 2.0, 5)
