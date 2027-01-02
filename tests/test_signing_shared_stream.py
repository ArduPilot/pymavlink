#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

"""Signed packets replayed on another connection must be rejected."""

import struct
import time


from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2


STREAM_LINK_ID = 7


def signed_command_long(timestamp, key):
    tx = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
    tx.signing.secret_key = key
    tx.signing.link_id = STREAM_LINK_ID
    tx.signing.sign_outgoing = True
    tx.signing.timestamp = timestamp
    return bytearray(
        tx.command_long_encode(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0).pack(tx)
    )


def parsed_types(conn, frame):
    return [m.get_type() for m in conn.mav.parse_buffer(bytearray(frame)) or []]


def current_timestamp():
    return int((time.time() - 1420070400) * 100 * 1000)


def test_replay_rejected_on_second_connection():
    key = b"1" * 32
    frame = signed_command_long(current_timestamp(), key)
    links = [
        mavutil.mavlink_connection("udpin:127.0.0.1:0")
        for _ in range(2)
    ]
    try:
        for conn in links:
            conn.setup_signing(key)

        assert parsed_types(links[0], frame) == ["COMMAND_LONG"]
        # a replay on the receiving link is rejected
        assert parsed_types(links[0], frame) == ["BAD_DATA"]
        # ... and so is the same packet replayed on another link
        assert parsed_types(links[1], frame) == ["BAD_DATA"]
    finally:
        for conn in links:
            conn.close()


def test_replay_rejected_after_reconnect():
    key = b"2" * 32
    frame = signed_command_long(current_timestamp(), key)
    for expected in ("COMMAND_LONG", "BAD_DATA"):
        conn = mavutil.mavlink_connection("udpin:127.0.0.1:0")
        try:
            conn.setup_signing(key)
            assert parsed_types(conn, frame) == [expected]
        finally:
            conn.close()


def test_different_keys_do_not_share_timestamps():
    keys = (b"3" * 32, b"4" * 32)
    timestamp = current_timestamp()
    links = [
        mavutil.mavlink_connection("udpin:127.0.0.1:0")
        for _ in range(2)
    ]
    try:
        for conn, key in zip(links, keys):
            conn.setup_signing(key)

        newer = signed_command_long(timestamp, keys[0])
        older = signed_command_long(timestamp - 1, keys[1])
        assert parsed_types(links[0], newer) == ["COMMAND_LONG"]
        # same link, system and component IDs, but a different key
        assert parsed_types(links[1], older) == ["COMMAND_LONG"]
    finally:
        for conn in links:
            conn.close()


def test_signed_log_can_be_read_twice(tmp_path):
    key = b"5" * 32
    log = tmp_path / "signed.tlog"
    log.write_bytes(
        struct.pack(">Q", int(time.time() * 1e6))
        + signed_command_long(current_timestamp(), key)
    )
    for _ in range(2):
        conn = mavutil.mavlink_connection(str(log))
        try:
            conn.setup_signing(key)
            assert conn.recv_msg().get_type() == "COMMAND_LONG"
        finally:
            conn.close()
