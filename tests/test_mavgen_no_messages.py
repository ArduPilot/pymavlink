"""A dialect is a set of messages: mavgen refuses an XML file which
defines none, not even through its includes."""
import pytest

from pymavlink.generator import mavgen

ENUMS = '''<enums>
  <enum name="PROBE_STATE">
    <entry value="1" name="PROBE_STATE_ON"><description>On.</description></entry>
  </enum>
</enums>'''

MESSAGE = '''<message id="17" name="PROBE">
  <description>Probe.</description>
  <field type="uint8_t" name="value">Value.</field>
</message>'''


def write_xml(path, includes=(), enums=False, messages=False, message=None):
    path.write_text('<?xml version="1.0"?>\n<mavlink>\n' +
                    ''.join('<include>%s</include>\n' % i for i in includes) +
                    '<version>3</version>\n<dialect>0</dialect>\n' +
                    (ENUMS if enums else '') +
                    # the schema requires <messages>, which may be empty
                    '<messages>' + (message or (MESSAGE if messages else '')) + '</messages>' +
                    '\n</mavlink>\n')
    return str(path)


def generate(tmp_path, xml, language='C', wire_protocol='2.0'):
    output = tmp_path / 'generated'
    ok = mavgen.mavgen(mavgen.Opts(output=str(output), language=language,
                                   wire_protocol=wire_protocol, validate=True), [xml])
    return ok, output


@pytest.mark.parametrize('language', ['C', 'C++11', 'Python3'])
def test_file_without_messages_is_not_a_dialect(tmp_path, language):
    xml = write_xml(tmp_path / 'enums.xml', enums=True)
    ok, output = generate(tmp_path, xml, language)
    assert not ok
    assert not output.exists()


@pytest.mark.parametrize('language', ['C', 'Python3'])
def test_dialect_of_messages_mavlink1_cannot_carry_is_still_a_dialect(tmp_path, language):
    # like icarous.xml, built for MAVLink 1 when pymavlink is installed
    xml = write_xml(tmp_path / 'high_ids.xml', message=MESSAGE.replace('id="17"', 'id="42000"'))
    ok, output = generate(tmp_path, xml, language, wire_protocol='1.0')
    assert ok


def test_file_without_messages_of_its_own_is_a_dialect_through_includes(tmp_path):
    # like all.xml, which only includes other files
    write_xml(tmp_path / 'base.xml', messages=True)
    xml = write_xml(tmp_path / 'top.xml', includes=['base.xml'], enums=True)
    ok, output = generate(tmp_path, xml)
    assert ok
    assert (output / 'top' / 'mavlink.h').exists()
