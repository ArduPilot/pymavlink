#!/usr/bin/env python3
"""
Module to test MAVXML
"""

import unittest
from unittest import mock
from importlib.resources import files as importlib_files

import contextlib
import importlib.util
import io
import os
import tempfile

from pymavlink.generator import mavgen
from pymavlink.generator.mavparse import MAVXML
from pymavlink.generator.mavparse import MAVParseError
from pymavlink.generator.mavparse import check_duplicates
from pymavlink.generator.mavparse import PROTOCOL_1_0
from pymavlink.generator.mavparse import PROTOCOL_2_0
from pymavlink.generator.mavparse import merge_enums

LOCATION_XML = '''<?xml version="1.0"?>
<mavlink>
  <version>3</version>
  <dialect>0</dialect>
  <enums>
    <enum name="MAV_CMD">
      <entry value="16" name="MAV_CMD_NAV_WAYPOINT" hasLocation="true" isDestination="true">
        <description>destination</description>
      </entry>
      <entry value="189" name="MAV_CMD_DO_LAND_START" hasLocation="true" isDestination="%s">
        <description>location, not a destination</description>
      </entry>
      <entry value="20" name="MAV_CMD_NAV_RETURN_TO_LAUNCH">
        <description>no location</description>
      </entry>
    </enum>
  </enums>
  <messages>
    <message id="0" name="HEARTBEAT">
      <description>heartbeat</description>
      <field type="uint8_t" name="type">type</field>
    </message>
  </messages>
</mavlink>
'''

PAYLOAD_XML = '''<?xml version="1.0"?>
<mavlink>
  <version>3</version>
  <dialect>0</dialect>
  <enums></enums>
  <messages>
    <message id="200" name="PAYLOAD_TEST">
      <description>payload of a chosen length</description>
      <field type="uint8_t[%d]" name="data">data</field>
    </message>
  </messages>
</mavlink>
'''

PAYLOAD_MULTI_XML = '''<?xml version="1.0"?>
<mavlink>
  <version>3</version>
  <dialect>0</dialect>
  <enums></enums>
  <messages>
    <message id="201" name="PAYLOAD_MULTI_TEST">
      <description>payload of a chosen length split over two fields</description>
      <field type="uint8_t[%d]" name="first">first</field>
%s      <field type="uint8_t[%d]" name="second">second</field>
    </message>
  </messages>
</mavlink>
'''


class MAVXMLTest(unittest.TestCase):
    """
    Class to test MAVXML
    """

    def test_fields_number(self):
        """Test that a message can have at most 64 fields"""
        test_filename = "64-fields.xml"
        test_filepath = importlib_files(__spec__.parent).joinpath(test_filename)
        xml = MAVXML(test_filepath)
        count = len(xml.message[0].fields)
        self.assertEqual(count, 64)

        test_filename = "65-fields.xml"
        test_filepath = importlib_files(__spec__.parent).joinpath(test_filename)
        with self.assertRaises(MAVParseError):
            _ = MAVXML(test_filepath)


    def test_payload_length(self):
        """Test that a message payload may be at most 255 bytes"""
        with tempfile.TemporaryDirectory() as directory:
            xml = MAVXML(self.write_payload_xml(directory, 255))
        self.assertEqual(xml.message[0].wire_length, 255)

        with tempfile.TemporaryDirectory() as directory:
            path = self.write_payload_xml(directory, 256)
            with self.assertRaises(MAVParseError):
                _ = MAVXML(path)

    def test_payload_length_multiple_fields(self):
        """Test the payload limit on a payload spread over several fields"""
        # 200 + 55 = 255 bytes over two fields is accepted
        with tempfile.TemporaryDirectory() as directory:
            xml = MAVXML(self.write_multi_field_payload_xml(directory, 200, 55))
        self.assertEqual(xml.message[0].wire_length, 255)

        # 200 + 56 = 256 bytes. Neither field is too long on its own, so the
        # message passes the per-field checks and only the payload length check
        # can reject it. Covered with the second field as a base field and as an
        # extension.
        for extension in (False, True):
            protocol = PROTOCOL_2_0 if extension else PROTOCOL_1_0
            with tempfile.TemporaryDirectory() as directory:
                path = self.write_multi_field_payload_xml(directory, 200, 56, extension)
                with self.assertRaises(MAVParseError):
                    _ = MAVXML(path, protocol)

    def write_location_xml(self, directory, is_destination="false"):
        path = os.path.join(directory, "location.xml")
        with open(path, "w", encoding="utf-8") as f:
            f.write(LOCATION_XML % is_destination)
        return path

    def write_payload_xml(self, directory, length):
        path = os.path.join(directory, "payload.xml")
        with open(path, "w", encoding="utf-8") as f:
            f.write(PAYLOAD_XML % length)
        return path

    def write_multi_field_payload_xml(self, directory, first, second, extension=False):
        path = os.path.join(directory, "payload-multi.xml")
        extensions = "      <extensions/>\n" if extension else ""
        with open(path, "w", encoding="utf-8") as f:
            f.write(PAYLOAD_MULTI_XML % (first, extensions, second))
        return path

    def test_location_attributes(self):
        """Test that hasLocation and isDestination are parsed"""
        with tempfile.TemporaryDirectory() as directory:
            xml = MAVXML(self.write_location_xml(directory))
        entries = {e.name: e for e in xml.enum[0].entry}
        self.assertTrue(entries["MAV_CMD_NAV_WAYPOINT"].has_location)
        self.assertTrue(entries["MAV_CMD_NAV_WAYPOINT"].is_destination)
        self.assertTrue(entries["MAV_CMD_DO_LAND_START"].has_location)
        self.assertFalse(entries["MAV_CMD_DO_LAND_START"].is_destination)
        self.assertFalse(entries["MAV_CMD_NAV_RETURN_TO_LAUNCH"].has_location)
        self.assertFalse(entries["MAV_CMD_NAV_RETURN_TO_LAUNCH"].is_destination)

    def test_invalid_is_destination(self):
        """Test that an invalid isDestination value raises an exception"""
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_location_xml(directory, is_destination="maybe")
            with self.assertRaises(MAVParseError):
                _ = MAVXML(path)

    def test_python_location_attributes(self):
        """Test that generated Python carries has_location and is_destination"""
        with tempfile.TemporaryDirectory() as directory:
            xml_path = self.write_location_xml(directory)
            output = os.path.join(directory, "location.py")
            opts = mavgen.Opts(output, wire_protocol="2.0", language="Python3", validate=False)
            self.assertTrue(mavgen.mavgen(opts, [xml_path]))
            spec = importlib.util.spec_from_file_location("location", output)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
        mav_cmd = module.enums["MAV_CMD"]
        self.assertTrue(mav_cmd[16].has_location)
        self.assertTrue(mav_cmd[16].is_destination)
        self.assertTrue(mav_cmd[189].has_location)
        self.assertFalse(mav_cmd[189].is_destination)
        self.assertFalse(mav_cmd[20].has_location)
        self.assertFalse(mav_cmd[20].is_destination)

    def test_isdestination_without_haslocation(self):
        """Test that an enum entry which is isDestination but not hasLocation
        is parsed with a warning, as older definitions mark some that way"""
        test_filename = "isdestination-without-haslocation.xml"
        test_filepath = importlib_files(__spec__.parent).joinpath(test_filename)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            xml = MAVXML(test_filepath)
        entry = xml.enum[0].entry[0]
        self.assertFalse(entry.has_location)
        self.assertTrue(entry.is_destination)
        self.assertIn("MAV_CMD_TEST is isDestination but not hasLocation", output.getvalue())

    def test_wire_protocol_version(self):
        """Test that an unknown MAVLink wire protocol version raises an exception"""
        with self.assertRaises(MAVParseError):
            _ = MAVXML(filename="", wire_protocol_version=42)


    def test_parse_time_from_source_date_epoch(self):
        """Test that SOURCE_DATE_EPOCH, when set, fixes parse_time"""
        test_filepath = importlib_files(__spec__.parent).joinpath("64-fields.xml")
        with mock.patch.dict(os.environ, {"SOURCE_DATE_EPOCH": "1700000000"}):
            xml = MAVXML(test_filepath)
        self.assertEqual(xml.parse_time, "Tue Nov 14 2023")


    def test_wip_deprecated_superseded(self):
        """Test that wip/deprecated/superseded are parsed for messages, enums and enum entries"""
        test_filename = "wip_deprecated_superseded.xml"
        test_filepath = importlib_files(__spec__.parent).joinpath(test_filename)
        xml = MAVXML(test_filepath)

        messages = {m.name: m for m in xml.message}
        self.assertTrue(messages["WIP_MESSAGE"].wip)
        self.assertIsNone(messages["WIP_MESSAGE"].deprecated)
        self.assertIsNone(messages["WIP_MESSAGE"].superseded)

        self.assertFalse(messages["DEPRECATED_MESSAGE"].wip)
        self.assertIsNotNone(messages["DEPRECATED_MESSAGE"].deprecated)
        self.assertEqual(messages["DEPRECATED_MESSAGE"].deprecated.since, "2024-01")
        self.assertEqual(messages["DEPRECATED_MESSAGE"].deprecated.replaced_by, "WIP_MESSAGE")

        self.assertFalse(messages["SUPERSEDED_MESSAGE"].wip)
        self.assertIsNotNone(messages["SUPERSEDED_MESSAGE"].superseded)
        self.assertEqual(messages["SUPERSEDED_MESSAGE"].superseded.since, "2024-01")
        self.assertEqual(messages["SUPERSEDED_MESSAGE"].superseded.replaced_by, "WIP_MESSAGE")

        enums = {e.name: e for e in xml.enum}
        self.assertTrue(enums["WIP_ENUM"].wip)
        self.assertIsNone(enums["WIP_ENUM"].deprecated)
        self.assertIsNone(enums["WIP_ENUM"].superseded)
        self.assertFalse(enums["DEPRECATED_ENUM"].wip)
        self.assertFalse(enums["SUPERSEDED_ENUM"].wip)
        self.assertFalse(enums["ENTRY_FLAGS_ENUM"].wip)
        self.assertIsNone(enums["ENTRY_FLAGS_ENUM"].deprecated)
        self.assertIsNone(enums["ENTRY_FLAGS_ENUM"].superseded)
        # an enum-level flag is not copied onto the parsed entries; the
        # generators apply it to unflagged entries themselves
        self.assertFalse(enums["WIP_ENUM"].entry[0].wip)

        self.assertIsNotNone(enums["DEPRECATED_ENUM"].deprecated)
        self.assertEqual(enums["DEPRECATED_ENUM"].deprecated.replaced_by, "SOME_OTHER_ENUM")
        self.assertIsNotNone(enums["SUPERSEDED_ENUM"].superseded)
        self.assertEqual(enums["SUPERSEDED_ENUM"].superseded.replaced_by, "SOME_OTHER_ENUM")

        entries = {e.name: e for e in enums["ENTRY_FLAGS_ENUM"].entry}
        self.assertTrue(entries["ENTRY_FLAGS_ENUM_WIP"].wip)
        self.assertIsNone(entries["ENTRY_FLAGS_ENUM_WIP"].deprecated)
        self.assertIsNone(entries["ENTRY_FLAGS_ENUM_WIP"].superseded)

        self.assertIsNotNone(entries["ENTRY_FLAGS_ENUM_DEPRECATED"].deprecated)
        self.assertEqual(entries["ENTRY_FLAGS_ENUM_DEPRECATED"].deprecated.replaced_by, "ENTRY_FLAGS_ENUM_WIP")

        self.assertIsNotNone(entries["ENTRY_FLAGS_ENUM_SUPERSEDED"].superseded)
        self.assertEqual(entries["ENTRY_FLAGS_ENUM_SUPERSEDED"].superseded.replaced_by, "ENTRY_FLAGS_ENUM_WIP")

        self.assertFalse(entries["ENTRY_FLAGS_ENUM_PLAIN"].wip)
        self.assertIsNone(entries["ENTRY_FLAGS_ENUM_PLAIN"].deprecated)
        self.assertIsNone(entries["ENTRY_FLAGS_ENUM_PLAIN"].superseded)

        # entries record the flags of the enum declaration they came from
        self.assertTrue(enums["WIP_ENUM"].entry[0].enum_wip)
        self.assertIsNotNone(enums["DEPRECATED_ENUM"].entry[0].enum_deprecated)
        self.assertIsNotNone(enums["SUPERSEDED_ENUM"].entry[0].enum_superseded)
        self.assertFalse(entries["ENTRY_FLAGS_ENUM_WIP"].enum_wip)
        self.assertIsNone(entries["ENTRY_FLAGS_ENUM_DEPRECATED"].enum_deprecated)
        self.assertIsNone(entries["ENTRY_FLAGS_ENUM_SUPERSEDED"].enum_superseded)


    def test_extended_enum_flags(self):
        """Test that merging an extended enum keeps each declaration's flags with its own entries"""
        dialect = MAVXML(importlib_files(__spec__.parent).joinpath("wip_deprecated_superseded.xml"))
        base = MAVXML(importlib_files(__spec__.parent).joinpath("wip_deprecated_superseded_base.xml"))
        # mavgen lists the including file before the files it includes
        merge_enums([dialect, base])

        enums = {e.name: e for e in dialect.enum}
        self.assertNotIn("EXTENDED_DEPRECATED_ENUM", [e.name for e in base.enum])
        self.assertNotIn("EXTENDED_WIP_ENUM", [e.name for e in base.enum])

        # flagged in the included file only: the merged enum and the
        # included file's entry are flagged, the extension's entry is not
        merged = enums["EXTENDED_DEPRECATED_ENUM"]
        self.assertIsNotNone(merged.deprecated)
        self.assertEqual(merged.deprecated.replaced_by, "SOME_OTHER_ENUM")
        entries = {e.name: e for e in merged.entry}
        self.assertIsNotNone(entries["EXTENDED_DEPRECATED_ENUM_FROM_FLAGGED_BASE"].enum_deprecated)
        self.assertIsNone(entries["EXTENDED_DEPRECATED_ENUM_FROM_UNFLAGGED_DIALECT"].enum_deprecated)
        self.assertIsNone(entries["EXTENDED_DEPRECATED_ENUM_ENUM_END"].enum_deprecated)

        # flagged in the including file only: the merged enum and the
        # including file's entry are flagged, the included file's entry is not
        merged = enums["EXTENDED_WIP_ENUM"]
        self.assertTrue(merged.wip)
        entries = {e.name: e for e in merged.entry}
        self.assertFalse(entries["EXTENDED_WIP_ENUM_FROM_UNFLAGGED_BASE"].enum_wip)
        self.assertTrue(entries["EXTENDED_WIP_ENUM_FROM_FLAGGED_DIALECT"].enum_wip)
        self.assertFalse(entries["EXTENDED_WIP_ENUM_ENUM_END"].enum_wip)

        # flagged in both files: the merged enum and both entries are flagged
        merged = enums["EXTENDED_BOTH_DEPRECATED_ENUM"]
        self.assertIsNotNone(merged.deprecated)
        entries = {e.name: e for e in merged.entry}
        self.assertIsNotNone(entries["EXTENDED_BOTH_DEPRECATED_ENUM_FROM_BASE"].enum_deprecated)
        self.assertIsNotNone(entries["EXTENDED_BOTH_DEPRECATED_ENUM_FROM_DIALECT"].enum_deprecated)


def enums_xml(enums, first_value=0):
    """Write a dialect holding only the given enums and parse it"""
    body = ""
    for name, entries in enums:
        body += f'<enum name="{name}">'
        for value, entry in enumerate(entries, first_value):
            body += f'<entry value="{value}" name="{entry}"/>'
        body += '</enum>'
    with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False) as f:
        f.write(f"<mavlink><enums>{body}</enums></mavlink>")
    try:
        return MAVXML(f.name)
    finally:
        os.remove(f.name)


class DuplicateEnumEntryNameTest(unittest.TestCase):
    """
    Enum entry names share one namespace in the generated code, so the
    same name must not appear in two different enums
    """

    def test_distinct_names_pass(self):
        xml = enums_xml([("ENUM_A", ["A_ONE", "A_TWO"]), ("ENUM_B", ["B_ONE"])])
        self.assertFalse(check_duplicates([xml]))

    def test_same_name_in_two_enums_fails(self):
        xml = enums_xml([("ENUM_A", ["SAME"]), ("ENUM_B", ["B_ONE", "SAME"])])
        self.assertTrue(check_duplicates([xml]))

    def test_same_name_in_two_enums_in_different_files_fails(self):
        child = enums_xml([("ENUM_B", ["SAME"])])
        parent = enums_xml([("ENUM_A", ["SAME"])])
        self.assertTrue(check_duplicates([child, parent]))

    def test_clash_with_generated_end_marker_fails(self):
        xml = enums_xml([("ENUM_A", ["A_ONE"]), ("ENUM_B", ["ENUM_A_ENUM_END"])])
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertTrue(check_duplicates([xml]))
        self.assertIn("ENUM_A (generated end marker)", out.getvalue())

    def test_enum_extended_in_another_file_passes(self):
        # A dialect adding entries to an enum from an included file (as
        # ardupilotmega.xml does with MAV_CMD) is merged into one enum.
        child = enums_xml([("ENUM_A", ["A_CHILD"])], first_value=10)
        parent = enums_xml([("ENUM_A", ["A_ONE", "A_TWO"])])
        self.assertFalse(check_duplicates([child, parent]))


class EmptyAttributeTest(unittest.TestCase):
    """
    Required identifier and numeric XML attributes must not be empty or
    whitespace-only, while deprecated/superseded metadata attributes may
    remain empty (e.g. replaced_by="" in common.xml).
    """

    def write_xml(self, directory, content):
        path = os.path.join(directory, "test.xml")
        with open(path, "w", encoding="utf-8") as f:
            f.write(content)
        return path

    def test_empty_and_whitespace_field_name_rejected(self):
        """Empty or blank field name fails in both MAVXML and mavgen --no-validate"""
        for bad_name in ("", "   "):
            xml_text = (
                '<?xml version="1.0"?>\n'
                '<mavlink>\n'
                '  <messages>\n'
                '    <message id="500" name="TEST_MESSAGE">\n'
                '      <description>test</description>\n'
                '      <field type="uint16_t" name="data1">Some data</field>\n'
                f'      <field type="uint16_t" name="{bad_name}"></field>\n'
                '      <field type="uint16_t" name="data3"></field>\n'
                '    </message>\n'
                '  </messages>\n'
                '</mavlink>\n'
            )
            with self.subTest(name=bad_name):
                with tempfile.TemporaryDirectory() as directory:
                    path = self.write_xml(directory, xml_text)
                    with self.assertRaises(MAVParseError) as ctx:
                        MAVXML(path, PROTOCOL_2_0)
                    self.assertIn(f'empty field "name" attribute at {path}:7', str(ctx.exception))

                    out_dir = os.path.join(directory, "out")
                    opts = mavgen.Opts(out_dir, wire_protocol=PROTOCOL_2_0, language="C", validate=False)
                    with self.assertRaises(MAVParseError) as ctx:
                        mavgen.mavgen(opts, [path])
                    self.assertIn(f'empty field "name" attribute at {path}:7', str(ctx.exception))

    def test_empty_required_code_attrs_rejected(self):
        """Empty identifier or numeric attributes report file and line in MAVParseError"""
        cases = [
            (
                'empty message "name" attribute',
                4,
                '<?xml version="1.0"?>\n<mavlink>\n  <messages>\n'
                '    <message id="1" name="">\n'
                '      <field type="uint8_t" name="a"/>\n'
                '    </message>\n  </messages>\n</mavlink>\n',
            ),
            (
                'empty message "id" attribute',
                4,
                '<?xml version="1.0"?>\n<mavlink>\n  <messages>\n'
                '    <message id="" name="M">\n'
                '      <field type="uint8_t" name="a"/>\n'
                '    </message>\n  </messages>\n</mavlink>\n',
            ),
            (
                'empty field "type" attribute',
                5,
                '<?xml version="1.0"?>\n<mavlink>\n  <messages>\n'
                '    <message id="1" name="M">\n'
                '      <field type="" name="a"/>\n'
                '    </message>\n  </messages>\n</mavlink>\n',
            ),
            (
                'empty enum "name" attribute',
                4,
                '<?xml version="1.0"?>\n<mavlink>\n  <enums>\n'
                '    <enum name="">\n'
                '      <entry value="0" name="E0"/>\n'
                '    </enum>\n  </enums>\n</mavlink>\n',
            ),
            (
                'empty enum entry "name" attribute',
                5,
                '<?xml version="1.0"?>\n<mavlink>\n  <enums>\n'
                '    <enum name="E">\n'
                '      <entry value="0" name=""/>\n'
                '    </enum>\n  </enums>\n</mavlink>\n',
            ),
            (
                'empty enum param "index" attribute',
                6,
                '<?xml version="1.0"?>\n<mavlink>\n  <enums>\n'
                '    <enum name="MAV_CMD">\n'
                '      <entry value="1" name="MAV_CMD_A">\n'
                '        <param index="">desc</param>\n'
                '      </entry>\n    </enum>\n  </enums>\n</mavlink>\n',
            ),
        ]
        for expected_msg, expected_line, xml_text in cases:
            with self.subTest(expected=expected_msg):
                with tempfile.TemporaryDirectory() as directory:
                    path = self.write_xml(directory, xml_text)
                    with self.assertRaises(MAVParseError) as ctx:
                        MAVXML(path, PROTOCOL_2_0)
                    self.assertIn(f"{expected_msg} at {path}:{expected_line}", str(ctx.exception))

    def test_empty_deprecated_and_superseded_attrs_allowed(self):
        """deprecated and superseded allow empty replaced_by (used in common.xml) and since"""
        xml_text = (
            '<?xml version="1.0"?>\n'
            '<mavlink>\n'
            '  <enums>\n'
            '    <enum name="E">\n'
            '      <deprecated since="2021-06" replaced_by=""/>\n'
            '      <entry value="0" name="E_OLD">\n'
            '        <superseded since="" replaced_by=""/>\n'
            '      </entry>\n'
            '    </enum>\n'
            '  </enums>\n'
            '  <messages>\n'
            '    <message id="1" name="M">\n'
            '      <deprecated since="2019-04" replaced_by=""/>\n'
            '      <description>d</description>\n'
            '      <field type="uint8_t" name="a"/>\n'
            '    </message>\n'
            '  </messages>\n'
            '</mavlink>\n'
        )
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_xml(directory, xml_text)
            xml = MAVXML(path, PROTOCOL_2_0)
        self.assertEqual(xml.enum[0].deprecated.replaced_by, "")
        self.assertEqual(xml.enum[0].entry[0].superseded.since, "")
        self.assertEqual(xml.enum[0].entry[0].superseded.replaced_by, "")
        self.assertEqual(xml.message[0].deprecated.replaced_by, "")


if __name__ == '__main__':
    unittest.main()
