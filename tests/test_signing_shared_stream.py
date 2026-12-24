#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

"""Signed packets replayed on another connection must be rejected."""

import time


from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2


KEY = bytes(range(32))
STREAM_LINK_ID = 7


def signed_command_long(timestamp):
    tx = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
    tx.signing.secret_key = KEY
    tx.signing.link_id = STREAM_LINK_ID
    tx.signing.sign_outgoing = True
    tx.signing.timestamp = timestamp
    return bytearray(
        tx.command_long_encode(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0).pack(tx)
    )


def parsed_types(conn, frame):
    return [m.get_type() for m in conn.mav.parse_buffer(bytearray(frame)) or []]


def test_replay_rejected_on_second_connection():
    timestamp = int((time.time() - 1420070400) * 100 * 1000)
    frame = signed_command_long(timestamp)
    links = [
        mavutil.mavlink_connection("udpin:127.0.0.1:0")
        for _ in range(2)
    ]
    try:
        for conn in links:
            conn.setup_signing(KEY)

        assert parsed_types(links[0], frame) == ["COMMAND_LONG"]
        # a replay on the receiving link is rejected
        assert parsed_types(links[0], frame) == ["BAD_DATA"]
        # ... and so is the same packet replayed on another link
        assert parsed_types(links[1], frame) == ["BAD_DATA"]
    finally:
        for conn in links:
            conn.close()
