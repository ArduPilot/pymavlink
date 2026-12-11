"""Test replay-state commits in generated Python receivers."""

import hashlib
import importlib.util
import struct
from pathlib import Path

import pytest

from pymavlink.generator import mavgen


KEY = bytes(range(32))
BASE_TIMESTAMP = 30000000
STREAM_KEY = (7, 1, 1)


@pytest.fixture(scope="module", params=["Python", "Python3"])
def mav(tmp_path_factory, request):
    xml = Path(__file__).parent / "snapshottests/resources/minimal.xml"
    output = tmp_path_factory.mktemp("signing-state") / "minimal.py"
    assert mavgen.mavgen(
        mavgen.Opts(output=str(output), language=request.param,
                    wire_protocol="2.0", validate=False),
        [str(xml)],
    )
    spec = importlib.util.spec_from_file_location(
        "signing_state_minimal", output)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def receiver(mav, permissive):
    rx = mav.MAVLink(None)
    rx.signing.secret_key = KEY
    rx.signing.timestamp = BASE_TIMESTAMP
    if permissive:
        rx.signing.allow_unsigned_callback = lambda _link, _msgid: True
    return rx


def heartbeat(mav, timestamp, invalid=False):
    tx = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    tx.signing.secret_key = KEY
    tx.signing.sign_outgoing = True
    tx.signing.link_id = STREAM_KEY[0]
    tx.signing.timestamp = timestamp
    message = mav.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3)
    packet = bytearray(message.pack(tx))
    assert hashlib.sha256(KEY + packet[:-6]).digest()[:6] == packet[-6:]
    if invalid:
        packet[-1] ^= 1  # Alter only the signature; leave the CRC intact.
        assert hashlib.sha256(KEY + packet[:-6]).digest()[:6] != packet[-6:]
    return bytes(packet)


def state(rx):
    return dict(rx.signing.stream_timestamps), rx.signing.timestamp


@pytest.mark.parametrize("permissive", [False, True])
@pytest.mark.parametrize("existing_stream", [False, True])
def test_invalid_signature_preserves_state_and_valid_suffix(
        mav, permissive, existing_stream):
    rx = receiver(mav, permissive)
    if existing_stream:
        assert rx.parse_char(heartbeat(mav, BASE_TIMESTAMP)) is not None
    before = state(rx)
    invalid = heartbeat(mav, BASE_TIMESTAMP + 10, invalid=True)
    if permissive:
        assert rx.parse_char(invalid) is not None
    else:
        with pytest.raises(mav.MAVError, match="signature"):
            rx.parse_char(invalid)
    assert state(rx) == before

    # Authentication failure must not prevent the next legitimate message.
    assert rx.parse_char(heartbeat(mav, BASE_TIMESTAMP + 1)) is not None
    assert rx.signing.stream_timestamps[STREAM_KEY] == BASE_TIMESTAMP + 1
    assert rx.signing.timestamp == BASE_TIMESTAMP + 1


@pytest.mark.parametrize("permissive", [False, True])
def test_valid_timestamps_advance_and_replay_preserves_state(mav, permissive):
    rx = receiver(mav, permissive)
    for timestamp in [BASE_TIMESTAMP + 1, BASE_TIMESTAMP + 2]:
        assert rx.parse_char(heartbeat(mav, timestamp)) is not None
        assert rx.signing.stream_timestamps[STREAM_KEY] == timestamp
        assert rx.signing.timestamp == timestamp
    before = state(rx)
    replay = heartbeat(mav, BASE_TIMESTAMP + 2)
    if permissive:
        assert rx.parse_char(replay) is not None
    else:
        with pytest.raises(mav.MAVError, match="signature"):
            rx.parse_char(replay)
    assert state(rx) == before


UNKNOWN_MSG_ID = 4000099


def unknown_packet(mav, timestamp=None, signed=False, invalid=False, src_system=1, src_component=1):
    payload = b"\x01\x02\x03\x04"
    incompat = mav.MAVLINK_IFLAG_SIGNED if signed else 0
    header = struct.pack(
        "<BBBBBBBHB",
        mav.PROTOCOL_MARKER_V2,
        len(payload),
        incompat,
        0,
        1,
        src_system,
        src_component,
        UNKNOWN_MSG_ID & 0xFFFF,
        UNKNOWN_MSG_ID >> 16,
    )
    crc = mav.x25crc(header[1:] + payload).crc
    packet = bytearray(header + payload + struct.pack("<H", crc))
    if signed:
        assert timestamp is not None
        ts_low = timestamp & 0xFFFFFFFF
        ts_high = (timestamp >> 32) & 0xFFFF
        packet.extend(struct.pack("<BIH", STREAM_KEY[0], ts_low, ts_high))
        sig = hashlib.sha256(KEY + packet).digest()[:6]
        packet.extend(sig)
        if invalid:
            packet[-1] ^= 1
    return bytes(packet)


def test_unknown_message_unsigned_rejected_when_signing_enabled(mav):
    rx = receiver(mav, permissive=False)
    before = state(rx)
    pkt = unknown_packet(mav, signed=False)
    with pytest.raises(mav.MAVError, match="Invalid signature"):
        rx.parse_char(pkt)
    assert state(rx) == before

    # With robust_parsing enabled, the rejected frame surfaces as BAD_DATA.
    rx_robust = receiver(mav, permissive=False)
    rx_robust.robust_parsing = True
    msg = rx_robust.parse_char(pkt)
    assert msg is not None
    assert msg.get_type() == "BAD_DATA"
    assert "Invalid signature" in msg.reason


def test_unknown_message_honors_allow_unsigned_callback(mav):
    seen_ids = []
    rx_allow = receiver(mav, permissive=False)
    rx_allow.signing.allow_unsigned_callback = lambda _link, msgid: (seen_ids.append(msgid) or True)
    msg = rx_allow.parse_char(unknown_packet(mav, signed=False))
    assert isinstance(msg, mav.MAVLink_unknown)
    assert msg.get_type() == f"UNKNOWN_{UNKNOWN_MSG_ID}"
    assert msg.get_signed() is False
    assert seen_ids == [UNKNOWN_MSG_ID]
    assert rx_allow.signing.unsigned_count == 1
    assert rx_allow.signing.reject_count == 0

    rx_deny = receiver(mav, permissive=False)
    rx_deny.signing.allow_unsigned_callback = lambda _link, _msgid: False
    with pytest.raises(mav.MAVError, match="Invalid signature"):
        rx_deny.parse_char(unknown_packet(mav, signed=False))
    assert rx_deny.signing.unsigned_count == 0
    assert rx_deny.signing.reject_count == 1


def test_unknown_message_signed_valid_invalid_and_replay(mav):
    rx = receiver(mav, permissive=False)
    before = state(rx)

    bad_pkt = unknown_packet(mav, timestamp=BASE_TIMESTAMP + 5, signed=True, invalid=True)
    with pytest.raises(mav.MAVError, match="Invalid signature"):
        rx.parse_char(bad_pkt)
    assert state(rx) == before
    assert rx.signing.badsig_count == 1
    assert rx.signing.goodsig_count == 0

    good_pkt = unknown_packet(mav, timestamp=BASE_TIMESTAMP + 1, signed=True, invalid=False)
    msg = rx.parse_char(good_pkt)
    assert isinstance(msg, mav.MAVLink_unknown)
    assert msg.get_type() == f"UNKNOWN_{UNKNOWN_MSG_ID}"
    assert msg.get_signed() is True
    assert msg.get_link_id() == STREAM_KEY[0]
    assert rx.signing.goodsig_count == 1
    assert rx.signing.stream_timestamps[STREAM_KEY] == BASE_TIMESTAMP + 1
    assert rx.signing.timestamp == BASE_TIMESTAMP + 1

    with pytest.raises(mav.MAVError, match="Invalid signature"):
        rx.parse_char(good_pkt)


def test_unknown_message_unsigned_allowed_without_signing(mav):
    rx = mav.MAVLink(None)
    msg = rx.parse_char(unknown_packet(mav, signed=False))
    assert isinstance(msg, mav.MAVLink_unknown)
    assert msg.get_type() == f"UNKNOWN_{UNKNOWN_MSG_ID}"
    assert msg.get_signed() is False


def test_unknown_message_preserves_header(mav):
    rx = receiver(mav, permissive=False)
    pkt = unknown_packet(
        mav,
        timestamp=BASE_TIMESTAMP + 1,
        signed=True,
        src_system=42,
        src_component=7,
    )
    msg = rx.parse_char(pkt)
    assert isinstance(msg, mav.MAVLink_unknown)
    assert msg.get_msgId() == mav.MAVLINK_MSG_ID_UNKNOWN
    assert msg.get_srcSystem() == 42
    assert msg.get_srcComponent() == 7
    assert msg.get_seq() == 1
    assert msg.get_header().mlen == 4
    assert msg.get_header().incompat_flags == mav.MAVLINK_IFLAG_SIGNED
    assert msg.get_signed() is True
    assert msg.get_link_id() == STREAM_KEY[0]

    rx_unsigned = mav.MAVLink(None)
    unsigned_msg = rx_unsigned.parse_char(
        unknown_packet(mav, signed=False, src_system=12, src_component=3)
    )
    assert isinstance(unsigned_msg, mav.MAVLink_unknown)
    assert unsigned_msg.get_msgId() == mav.MAVLINK_MSG_ID_UNKNOWN
    assert unsigned_msg.get_srcSystem() == 12
    assert unsigned_msg.get_srcComponent() == 3
    assert unsigned_msg.get_seq() == 1
    assert unsigned_msg.get_header().mlen == 4
    assert unsigned_msg.get_header().incompat_flags == 0
    assert unsigned_msg.get_signed() is False
