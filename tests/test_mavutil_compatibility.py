#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import importlib
import importlib.util
import contextlib
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time
import types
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

    @contextlib.contextmanager
    def nested_modules(self, suffix):
        modules = {}
        with contextlib.ExitStack() as stack:
            for version in ("10", "20"):
                parent = importlib.import_module("pymavlink.dialects.v" + version)
                for part in suffix.split(".")[:-1]:
                    package = types.ModuleType(parent.__name__ + "." + part)
                    package.__path__ = []
                    modules[package.__name__] = package
                    stack.enter_context(mock.patch.object(parent, part, package, create=True))
                    parent = package
                name = "pymavlink.dialects.v" + version + "." + suffix
                spec = importlib.util.spec_from_file_location(name, self.module(version, "ardupilotmega").__file__)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                modules[name] = module
                stack.enter_context(mock.patch.object(parent, suffix.split(".")[-1], module, create=True))
            stack.enter_context(mock.patch.dict(sys.modules, modules))
            yield modules

    def test_nested_dialect_upgrade_keeps_full_suffix(self):
        for suffix in ("vendor.common", "vendor.labflight", "vendor.deep.common"):
            for other_default in (False, True):
                with self.subTest(suffix=suffix, other_default=other_default), self.nested_modules(suffix) as modules:
                    self.configure(False, suffix)
                    link = mavutil.mavfile(None, "nested")
                    if other_default:
                        mavutil.set_dialect("common")
                    encoder = self.module("20", "ardupilotmega").MAVLink(None)
                    packet = encoder.ahrs2_encode(0.1, 0.2, 0.3, 4, 5, 6).pack(encoder)
                    link.recv = mock.Mock(side_effect=[packet, b""])
                    message = link.recv_msg()
                    self.assertEqual(message.get_type(), "AHRS2")
                    self.assertEqual((message.lat, message.lng), (5, 6))
                    self.assertIs(link.mav.__class__, modules["pymavlink.dialects.v20." + suffix].MAVLink)
                    self.assertTrue(mavutil.mavlink20())
                    self.assertEqual(mavutil.current_dialect, "common" if other_default else suffix)

    def test_external_dialect_upgrade_uses_current_default(self):
        for default in ("common", "ardupilotmega"):
            for initial_v2 in (False, True):
                for wire_version in ("10", "20"):
                    for replace_parser in (False, True):
                        with self.subTest(default=default, initial_v2=initial_v2,
                                          wire=wire_version, replace_parser=replace_parser):
                            self.configure(initial_v2, "minimal" if replace_parser else default)
                            spec = importlib.util.spec_from_file_location(
                                "external_dialect", self.module("20" if initial_v2 else "10", "ardupilotmega").__file__)
                            external = importlib.util.module_from_spec(spec)
                            spec.loader.exec_module(external)
                            if replace_parser:
                                link = mavutil.mavfile(None, "runtime external")
                                link.mav = external.MAVLink(link)
                                mavutil.set_dialect(default)
                            else:
                                self.configure(initial_v2, default)
                                with mock.patch.object(mavutil, "mavlink", external):
                                    link = mavutil.mavfile(None, "external")
                            signing = link.mav.signing
                            signed = wire_version == "20"
                            if signed:
                                signing.secret_key = bytes(range(32))
                            link.mav.srcSystem, link.mav.srcComponent = 91, 92
                            link.target_system = 77
                            callback = mock.Mock()
                            link.mav.set_callback(callback, "external", marker=1)
                            encoder = self.module(wire_version).MAVLink(None, srcSystem=77, srcComponent=1)
                            if signed:
                                encoder.signing.secret_key = signing.secret_key
                                encoder.signing.sign_outgoing = True
                                encoder.signing.timestamp = 123456
                            packet = encoder.gps_raw_int_encode(0, 3, 100, 200, 300, 1, 2, 3, 4, 5).pack(encoder)
                            link.recv = mock.Mock(side_effect=[packet, b""])
                            self.assertEqual(link.recv_msg().get_type(), "GPS_RAW_INT")
                            self.assertEqual(link.sysid_state[77].messages["HOME"].lat, 100)
                            upgraded = not initial_v2 and wire_version == "20"
                            expected = self.module("20", default).MAVLink if upgraded else external.MAVLink
                            self.assertIs(link.mav.__class__, expected)
                            self.assertEqual((link.mav.srcSystem, link.mav.srcComponent), (91, 92))
                            self.assertIs(link.mav.signing, signing)
                            self.assertEqual(signing.goodsig_count, int(signed))
                            self.assertIs(link.mav.callback, callback)
                            self.assertEqual(link.mav.callback_args, ("external",))
                            self.assertEqual(link.mav.callback_kwargs, {"marker": 1})
                            callback.assert_called_once()
                            self.assertEqual(mavutil.current_dialect, default)
                            self.assertEqual(mavutil.mavlink20(), initial_v2 or wire_version == "20")

    def test_missing_nested_v20_generation_keeps_full_suffix(self):
        from pymavlink.generator import mavgen

        with self.nested_modules("vendor.labflight") as modules:
            self.configure(False)
            with mock.patch.object(mavutil, "mavlink", modules["pymavlink.dialects.v10.vendor.labflight"]):
                link = mavutil.mavfile(None, "generate nested")
            name = "pymavlink.dialects.v20.vendor.labflight"
            with mock.patch.object(importlib, "import_module",
                                   side_effect=[ModuleNotFoundError(name=name), modules[name]]), \
                    mock.patch.object(mavgen, "mavgen_python_dialect") as generate:
                link.auto_mavlink_version(b"\xfd")
            generate.assert_called_once_with("vendor.labflight", "2.0")
            self.assertIs(link.mav.__class__, modules[name].MAVLink)

    def test_runtime_dialect_without_state_constants(self):
        constants = ("MAV_TYPE_FIXED_WING", "MAV_AUTOPILOT_GENERIC")
        for version in ("10", "20"):
            for missing in (constants[:1], constants[1:], constants):
                with self.subTest(version=version, missing=missing):
                    self.configure(version == "20", "ardupilotmega")
                    dialect = self.module(version)
                    link = mavutil.mavfile(None, "missing constants")
                    link.mav = dialect.MAVLink(link)
                    defaults = tuple(getattr(dialect, name) for name in constants)
                    with contextlib.ExitStack() as stack:
                        for name in missing:
                            stack.enter_context(mock.patch.object(dialect, name))
                            delattr(dialect, name)
                        link.target_system = 55
                        encoder = dialect.MAVLink(None, srcSystem=77, srcComponent=1)
                        message = link.mav.parse_char(encoder.mission_current_encode(3).pack(encoder))
                        link.post_message(message)
                        for sysid in (55, 77):
                            state = link.sysid_state[sysid]
                            self.assertEqual((state.mav_type, state.mav_autopilot), defaults)
                            self.assertIn("HOME", state.messages)

    def test_runtime_standalone_icarous_parser(self):
        for version2 in (False, True):
            with self.subTest(initial_v2=version2):
                self.configure(version2)
                link = mavutil.mavfile(None, "runtime standalone")
                dialect = self.module("20", "icarous")
                link.mav = dialect.MAVLink(link)
                link.WIRE_PROTOCOL_VERSION = "2.0"
                link.target_system = 55
                encoder = dialect.MAVLink(None, srcSystem=77, srcComponent=1)
                link.recv = mock.Mock(side_effect=[encoder.icarous_heartbeat_encode(1).pack(encoder), b""])
                self.assertEqual(link.recv_msg().get_type(), "ICAROUS_HEARTBEAT")
                for sysid in (55, 77):
                    state = link.sysid_state[sysid]
                    self.assertEqual(state.mav_type, self.module("20").MAV_TYPE_FIXED_WING)
                    self.assertEqual(state.mav_autopilot, self.module("20").MAV_AUTOPILOT_GENERIC)

    def test_sparse_parser_state_can_later_receive_gps_for_same_system(self):
        for initial_v2 in (False, True):
            for default in ("common", "ardupilotmega"):
                for sparse in ("minimal", "icarous"):
                    for target_first in (False, True):
                        with self.subTest(initial_v2=initial_v2, default=default,
                                          sparse=sparse, target_first=target_first):
                            self.configure(initial_v2, default)
                            link = mavutil.mavfile(None, "stateful dialect change")
                            dialect = self.module("20", sparse)
                            link.mav = dialect.MAVLink(link)
                            link.WIRE_PROTOCOL_VERSION = "2.0"
                            if target_first:
                                link.target_system = 77
                            else:
                                encoder = dialect.MAVLink(None, srcSystem=77, srcComponent=1)
                                first = (encoder.icarous_heartbeat_encode(1) if sparse == "icarous" else
                                         encoder.heartbeat_encode(2, 3, 0, 0, 4))
                                link.post_message(link.mav.parse_char(first.pack(encoder)))
                            state = link.sysid_state[77]
                            self.assertIn("HOME", state.messages)
                            self.assertEqual(state.messages["HOME"].fix_type, 0)
                            link.mav = self.module("20").MAVLink(link)
                            encoder = self.module("20").MAVLink(None, srcSystem=77, srcComponent=1)
                            for latitude in (100, 999):
                                frame = encoder.gps_raw_int_encode(0, 3, latitude, 200, 300, 1, 2, 3, 4, 5).pack(encoder)
                                link.post_message(link.mav.parse_char(frame))
                                self.assertIs(link.sysid_state[77], state)
                                self.assertEqual(state.messages["HOME"].lat, 100)

    def test_promoted_global_waypoint_alias_with_minimal_receiver(self):
        common2 = self.module("20")
        # A previously imported module must not supply the side effect under test.
        with mock.patch.object(common2, "MAVLink_waypoint_message", create=True):
            del common2.MAVLink_waypoint_message
            self.configure(False, "minimal")
            receiver = mavutil.mavfile(None, "minimal receiver")
            mavutil.set_dialect("common")
            other = mavutil.mavfile(None, "common default")
            other_parser = other.mav
            self.assertNotIn(77, receiver.sysid_state)
            self.assertFalse(hasattr(common2, "MAVLink_waypoint_message"))
            encoder = self.module("20", "minimal").MAVLink(None, srcSystem=77, srcComponent=1)
            frame = encoder.heartbeat_encode(2, 3, 0, 0, 4).pack(encoder)
            receiver.recv = mock.Mock(side_effect=[frame, b""])
            self.assertEqual(receiver.recv_msg().get_type(), "HEARTBEAT")
            self.assertIs(other.mav, other_parser)
            self.assertIs(mavutil.mavlink, common2)
            self.assertIs(mavutil.mavlink.MAVLink_waypoint_message, common2.MAVLink_mission_item_message)

    def test_state_placeholder_does_not_assume_receiving_gps_signature(self):
        self.configure(True, "common")
        link = mavutil.mavfile(None, "custom GPS constructor")
        dialect = self.module("20", "ardupilotmega")
        link.mav = dialect.MAVLink(link)

        def custom_gps_requires_extra(time_usec, fix_type, lat, lon, alt, eph, epv, vel, cog, satellites_visible,
                                      vendor_quality):
            raise AssertionError("the receiving dialect must not construct the global HOME placeholder")

        with mock.patch.object(dialect, "MAVLink_gps_raw_int_message", side_effect=custom_gps_requires_extra) as factory:
            link.target_system = 77
            self.assertEqual(link.sysid_state[77].messages["HOME"].fix_type, 0)
            factory.assert_not_called()
        encoder = dialect.MAVLink(None, srcSystem=77, srcComponent=1)
        message = link.mav.parse_char(encoder.gps_raw_int_encode(0, 3, 100, 200, 300, 1, 2, 3, 4, 5).pack(encoder))
        link.post_message(message)
        self.assertEqual(link.sysid_state[77].messages["HOME"].lat, 100)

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
                        # Match upstream's minimal-global state until real GPS data arrives.
                        self.assertNotIn("HOME", link.sysid_state[66].messages)
                        state = link.sysid_state[66]
                        link.auto_mavlink_version(b"\xfd")
                        expected_module = parser_class.__module__ if version2 else "pymavlink.dialects.v20." + replacement
                        self.assertEqual(link.mav.__class__.__module__, expected_module)
                        self.assertEqual((link.mav.srcSystem, link.mav.srcComponent), (91, 92))
                        self.assertEqual(mavutil.current_dialect, "minimal")
                        encoder = self.module("20", replacement).MAVLink(None, srcSystem=66, srcComponent=1)
                        for fix, latitude, home_latitude in ((1, 10, 10), (3, 100, 100), (3, 999, 100)):
                            frame = encoder.gps_raw_int_encode(0, fix, latitude, 200, 300, 1, 2, 3, 4, 5).pack(encoder)
                            message = link.mav.parse_char(frame)
                            self.assertEqual(message.get_type(), "GPS_RAW_INT")
                            link.post_message(message)
                            self.assertIs(link.sysid_state[66], state)
                            self.assertEqual(state.messages["HOME"].lat, home_latitude)
                        encoder = self.module("20", replacement).MAVLink(None, srcSystem=77, srcComponent=1)
                        frame = encoder.gps_raw_int_encode(0, 3, 300, 200, 300, 1, 2, 3, 4, 5).pack(encoder)
                        link.post_message(link.mav.parse_char(frame))
                        self.assertEqual(link.sysid_state[77].messages["HOME"].lat, 300)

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
                                deadline = time.monotonic() + 1
                                while upper > 0 and not data and time.monotonic() < deadline:
                                    link.select(max(0, deadline - time.monotonic()))
                                    data = link.recv(value)
                                if upper > 0:
                                    self.assertGreater(len(data), 0)
                                self.assertLessEqual(len(data), upper)
                                self.assertIsNotNone(link.port)
                                self.assertGreaterEqual(link.port.fileno(), 0)
                                if upper == 0:
                                    self.assertEqual(data, b"")
                                    data = link.recv(1)
                                    while not data and time.monotonic() < deadline:
                                        link.select(max(0, deadline - time.monotonic()))
                                        data = link.recv(1)
                                    self.assertGreater(len(data), 0)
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
