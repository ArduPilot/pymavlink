import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

from pymavlink import mavtestgen


class TestMavtestgen(unittest.TestCase):
    def test_generate_outputs(self):
        with tempfile.TemporaryDirectory() as directory:
            definition = Path(directory) / "mixed.xml"
            definition.write_text("""<mavlink><messages>
                <message id="1111" name="MIXED">
                    <field type="char[8]" name="label"/>
                    <field type="uint16_t[3]" name="samples"/>
                    <field type="int64_t" name="count"/>
                    <field type="float" name="value"/>
                    <field type="int8_t[3]" name="signed_samples"/>
                </message>
            </messages></mavlink>""")
            output = Path(directory) / "mavtest"
            mavtestgen.main(["--wire-protocol", "2.0", "-o", str(output), str(definition)])
            namespace = {}
            exec(compile(output.with_suffix(".py").read_text(), "mavtest.py", "exec"), namespace)
            mav = Mock()
            namespace["generate_outputs"](mav)
            fields = mav.mixed_send.call_args[1]
            self.assertIsInstance(fields["label"], bytes)
            self.assertLessEqual(len(fields["label"]), 8)
            self.assertEqual(len(fields["samples"]), 3)
            self.assertEqual(fields["signed_samples"], [-45, -44, -43])
            self.assertLess(fields["count"], 2**63)
            self.assertIsInstance(fields["value"], float)
            self.assertIn("mavlink_msg_mixed_send(chan,", output.with_suffix(".h").read_text())

    def test_include_and_wire_protocol(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "root.xml"
            root.write_text("<mavlink><include>child.xml</include><include>./child.xml</include></mavlink>")
            child = Path(directory) / "child.xml"
            child.write_text("""<mavlink><messages>
                <message id="1" name="LOW"><field type="uint8_t" name="x"/></message>
                <message id="256" name="HIGH"><field type="uint8_t" name="x"/></message>
            </messages></mavlink>""")
            output = Path(directory) / "mavtest"
            for protocol in ("1.0", "2.0"):
                mavtestgen.main(["--wire-protocol", protocol, "-o", str(output), str(root)])
                generated = output.with_suffix(".py").read_text()
                self.assertEqual(generated.count("mav.low_send("), 1)
                self.assertEqual("mav.high_send(" in generated, protocol == "2.0")

    def test_duplicate_messages(self):
        definition = Path(__file__).parent / "generation" / "root.xml"
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "mavtest"
            duplicate = Path(directory) / "duplicate.xml"
            duplicate.write_bytes(definition.read_bytes())
            with self.assertRaises(SystemExit) as error:
                mavtestgen.main(["--wire-protocol", "2.0", "-o", str(output), str(definition), str(duplicate)])
            self.assertEqual(error.exception.code, 1)
            self.assertFalse(output.with_suffix(".py").exists())
            self.assertFalse(output.with_suffix(".h").exists())
