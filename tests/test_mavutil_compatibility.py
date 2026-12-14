#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import importlib
import os
import socket
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from pymavlink import mavutil, mavwp


class TestMavutilCompatibility(unittest.TestCase):
    def setUp(self):
        environment = mock.patch.dict(os.environ)
        environment.start()
        self.addCleanup(environment.stop)
        for attribute in ("mavlink", "current_dialect", "mavfile_global"):
            patch = mock.patch.object(mavutil, attribute, getattr(mavutil, attribute))
            patch.start()
            self.addCleanup(patch.stop)

    def configure(self, version2, dialect="common"):
        if version2:
            os.environ["MAVLINK20"] = "1"
        else:
            os.environ.pop("MAVLINK20", None)
        mavutil.set_dialect(dialect)

    @staticmethod
    def module(version, dialect="common"):
        return importlib.import_module("pymavlink.dialects.v%s.%s" % (version, dialect))

    def test_global_v2_promotion_loaders_and_signed_global_message(self):
        for version2 in (False, True):
            with self.subTest(initial_v2=version2), tempfile.TemporaryDirectory() as directory:
                self.configure(version2)
                link = mavutil.mavfile(None, "global promotion")
                link.auto_mavlink_version(b"\xfd")
                self.assertTrue(mavutil.mavlink20())
                self.assertEqual(mavutil.mavlink.WIRE_PROTOCOL_VERSION, "2.0")
                link.mav.signing.secret_key = bytes(range(32))
                link.mav.signing.sign_outgoing = True
                link.mav.signing.timestamp = 123456
                message = mavutil.mavlink.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3)
                packet = message.pack(link.mav)
                self.assertEqual(packet[0], 253)
                verifier = self.module("20").MAVLink(None)
                verifier.signing.secret_key = bytes(range(32))
                self.assertEqual(verifier.parse_char(packet).get_type(), "HEARTBEAT")
                self.assertEqual(verifier.signing.goodsig_count, 1)
                for filename, text, loader in (
                    ("fence", "1 2\n1 2\n3 4\n5 6\n1 2\n", mavwp.MissionItemProtocol_Fence),
                    ("rally", "RALLY 1 2 100 0 0 0\n", mavwp.MissionItemProtocol_Rally),
                ):
                    path = Path(directory) / filename
                    path.write_text(text)
                    instance = loader()
                    instance.load(str(path))
                    self.assertGreater(instance.count(), 0)

    def test_mixed_dialects_creation_and_upgrade_orders(self):
        for version2 in (False, True):
            for order in (("common", "minimal"), ("minimal", "common"), ("common", "common")):
                for upgrade_first in (0, 1):
                    with self.subTest(initial_v2=version2, order=order, upgrade_first=upgrade_first):
                        self.configure(version2)
                        links = []
                        for name in order:
                            mavutil.set_dialect(name)
                            links.append(mavutil.mavfile(None, name))
                        other = links[1 - upgrade_first].mav
                        links[upgrade_first].auto_mavlink_version(b"\xfd")
                        self.assertIs(links[1 - upgrade_first].mav, other)
                        self.assertEqual(mavutil.current_dialect, order[-1])
                        self.assertEqual(mavutil.mavlink.__name__, "pymavlink.dialects.v20." + order[-1])
                        default = mavutil.mavfile(None, "default")
                        self.assertIs(default.mav.__class__, mavutil.mavlink.MAVLink)
                        links[1 - upgrade_first].auto_mavlink_version(b"\xfd")
                        for name, link in zip(order, links):
                            self.assertEqual(link.mav.__class__.__module__, "pymavlink.dialects.v20." + name)
                            link.target_system = 55
                            if name == "common":
                                for sysid in (0, 55, 77, 77):
                                    encoder = self.module("20").MAVLink(None, srcSystem=sysid, srcComponent=1)
                                    packet = encoder.gps_raw_int_encode(0, 3, 100, 200, 300, 1, 2, 3, 4, 5).pack(encoder)
                                    message = link.mav.parse_char(packet)
                                    self.assertEqual(message.get_type(), "GPS_RAW_INT")
                                    link.post_message(message)
                                    self.assertEqual(link.sysid_state[sysid].messages["HOME"].lat, 100)

    def test_script_subclass_and_runtime_generated_parser_replacement(self):
        for version2 in (False, True):
            for replacement in ("common", "ardupilotmega"):
                for subclass in (False, True):
                    with self.subTest(initial_v2=version2, replacement=replacement, subclass=subclass):
                        self.configure(version2, "minimal")
                        link = mavutil.mavfile(None, "runtime replacement")
                        module = self.module("20" if version2 else "10", replacement)
                        parser_class = module.MAVLink
                        if subclass:
                            class Custom(parser_class):
                                pass
                            parser_class = Custom
                        link.mav = parser_class(link, srcSystem=91, srcComponent=92)
                        link.target_system = 66
                        self.assertIn("HOME", link.sysid_state[66].messages)
                        link.auto_mavlink_version(b"\xfd")
                        expected_module = parser_class.__module__ if version2 else "pymavlink.dialects.v20." + replacement
                        self.assertEqual(link.mav.__class__.__module__, expected_module)
                        self.assertEqual((link.mav.srcSystem, link.mav.srcComponent), (91, 92))
                        self.assertEqual(mavutil.current_dialect, "minimal")

    def test_timestamped_and_raw_logs_v2_only_filtered_and_unfiltered(self):
        for version2 in (False, True):
            for raw in (False, True):
                for filtered in (False, True):
                    with self.subTest(initial_v2=version2, raw=raw, filtered=filtered), \
                            tempfile.TemporaryDirectory() as directory:
                        self.configure(version2)
                        encoder = self.module("20").MAVLink(None, srcSystem=42, srcComponent=1)
                        messages = [encoder.heartbeat_encode(2, 3, 0, 0, 4),
                                    encoder.protocol_version_encode(200, 100, 200, [0] * 8, [0] * 8),
                                    encoder.debug_float_array_encode(123, b"test", 7),
                                    encoder.heartbeat_encode(2, 3, 0, 0, 4)]
                        path = Path(directory) / ("test.mavlink" if raw else "test.tlog")
                        with path.open("wb") as output:
                            for index, message in enumerate(messages, 1):
                                if not raw:
                                    output.write(struct.pack(">Q", index * 1000000))
                                output.write(message.pack(encoder))
                        link = mavutil.mavlink_connection(str(path), notimestamps=raw)
                        try:
                            found = []
                            timestamps = []
                            while True:
                                message = link.recv_match(type=["PROTOCOL_VERSION", "DEBUG_FLOAT_ARRAY"] if filtered else None)
                                if message is None:
                                    break
                                found.append(message.get_type())
                                timestamps.append(message._timestamp)
                            expected = (["PROTOCOL_VERSION", "DEBUG_FLOAT_ARRAY"] if filtered
                                        else [msg.get_type() for msg in messages])
                            self.assertEqual(found, expected)
                            if not raw:
                                self.assertEqual(timestamps, [2, 3] if filtered else [1, 2, 3, 4])
                            self.assertTrue(mavutil.mavlink20())
                        finally:
                            link.close()

    def test_recv_index_contract_on_accept_and_established_client(self):
        class Index:
            def __init__(self, value):
                self.value = value

            def __index__(self):
                return self.value

        cases = [(None, None), (0, None), (1, None), (32, None), (Index(0), None),
                 (Index(1), None), (True, None), (-1, ValueError), (Index(-1), ValueError),
                 (1.0, TypeError), ("1", TypeError), (sys.maxsize + 1, OverflowError),
                 (Index(sys.maxsize + 1), OverflowError), (-sys.maxsize - 2, OverflowError)]
        for established in (False, True):
            for value, error in cases:
                with self.subTest(established=established, value=value):
                    link = mavutil.mavtcpin("127.0.0.1:0")
                    try:
                        with socket.create_connection(link.listen.getsockname()) as client:
                            if established:
                                link.recv(0)
                            client.sendall(b"x" * 32)
                            self.assertTrue(link.select(1))
                            if error:
                                with self.assertRaises(error):
                                    link.recv(value)
                            else:
                                data = link.recv(value)
                                upper = 8 if value is None else value.__index__()
                                self.assertLessEqual(len(data), upper)
                                self.assertIsNotNone(link.port)
                                self.assertGreaterEqual(link.port.fileno(), 0)
                                if upper == 0:
                                    self.assertEqual(data, b"")
                                    self.assertGreater(len(link.recv(1)), 0)
                    finally:
                        link.close()

    def test_mavsearch_types_clean_subprocess(self):
        tool = Path(__file__).resolve().parents[1] / "tools/mavsearch.py"
        encoder = self.module("20").MAVLink(None)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "search.tlog"
            with path.open("wb") as output:
                for message in (encoder.heartbeat_encode(2, 3, 0, 0, 4),
                                encoder.protocol_version_encode(200, 100, 200, [0] * 8, [0] * 8),
                                encoder.debug_float_array_encode(123, b"test", 7),
                                encoder.heartbeat_encode(2, 3, 0, 0, 4)):
                    output.write(struct.pack(">Q", 1000000) + message.pack(encoder))
            for version2 in (False, True):
                with self.subTest(initial_v2=version2):
                    env = dict(os.environ)
                    env.pop("MAVLINK20", None)
                    env["MAVLINK_DIALECT"] = "common"
                    if version2:
                        env["MAVLINK20"] = "1"
                    result = subprocess.run([sys.executable, str(tool), "--types",
                                             "PROTOCOL_VERSION,DEBUG_FLOAT_ARRAY", str(path)],
                                            env=env, capture_output=True, text=True, timeout=10, check=True)
                    self.assertIn("PROTOCOL_VERSION", result.stdout)
                    self.assertIn("DEBUG_FLOAT_ARRAY", result.stdout)


if __name__ == "__main__":
    unittest.main()
