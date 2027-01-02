#!/usr/bin/env python3
"""
Generated Python message classes accept str for char array fields (issue #1225).
"""

import importlib.util
from pathlib import Path
import sys

import pytest

try:
    from pymavlink.generator import mavgen
except ModuleNotFoundError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from generator import mavgen

COMMON_XML = Path(__file__).parent / "snapshottests" / "resources" / "common.xml"


@pytest.fixture(scope="module")
def generated_module(tmp_path_factory):
    output = tmp_path_factory.mktemp("mavgen") / "mavlink_gen.py"
    assert mavgen.mavgen(mavgen.Opts(output=str(output), language="Python3",
                                     wire_protocol="2.0", validate=False),
                         [str(COMMON_XML)])
    spec = importlib.util.spec_from_file_location("mavlink_gen", output)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("value", [
    "ATC_RAT_PIT_P",
    b"ATC_RAT_PIT_P",
    bytearray(b"ATC_RAT_PIT_P"),
])
def test_char_field_accepts_bytes_like(generated_module, value):
    message = generated_module.MAVLink_param_request_read_message(1, 1, value, -1)
    assert message.param_id == "ATC_RAT_PIT_P"
    assert bytes(message._param_id_raw).rstrip(b"\x00") == b"ATC_RAT_PIT_P"


def test_char_field_send_accepts_str(generated_module):
    mav = generated_module.MAVLink("", 1, 1)
    sent = []
    mav.send = lambda buf, force_mavlink1=False: sent.append(buf)
    mav.param_request_read_send(1, 1, "ATC_RAT_PIT_P", -1)
    assert len(sent) == 1
