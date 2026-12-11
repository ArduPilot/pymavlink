#!/usr/bin/env python3
"""
Single-file generators create the folder they write into (issue #325).
"""

from pathlib import Path
import sys

import pytest

try:
    from pymavlink.generator import mavgen
except ModuleNotFoundError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from generator import mavgen

TEST_XML = Path(__file__).parent / "snapshottests" / "resources" / "minimal.xml"


@pytest.mark.parametrize("language, output_name", [
    ("Python", "mavlink.py"),
    ("JavaScript", "mavlink.js"),
    ("JavaScript_NextGen", "mavlink.js"),
    ("WLua", "mavlink.lua"),
])
def test_single_file_output_in_missing_folder(tmp_path, language, output_name):
    output = tmp_path / "does" / "not" / "exist" / output_name
    assert mavgen.mavgen(mavgen.Opts(output=str(output), language=language,
                                     wire_protocol="2.0", validate=False),
                         [str(TEST_XML)])
    assert output.is_file()
