"""A dialect is a set of messages: mavgen refuses an XML file which
defines none, not even through its includes, and the C generator gives
no mavlink.h to an included file without messages."""
import shutil
import subprocess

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


@pytest.mark.parametrize('language', ['c', 'cpp'])
def test_included_file_without_messages_has_no_mavlink_h(tmp_path, language):
    write_xml(tmp_path / 'enums.xml', enums=True)
    xml = write_xml(tmp_path / 'dialect.xml', includes=['enums.xml'], messages=True)
    ok, output = generate(tmp_path, xml)
    assert ok
    assert (output / 'dialect' / 'mavlink.h').exists()
    assert (output / 'enums' / 'enums.h').exists()
    assert not (output / 'enums' / 'mavlink.h').exists()

    # the dialect still builds with the included enums, and finds its message
    compiler = shutil.which('gcc' if language == 'c' else 'g++')
    if compiler is None:
        pytest.skip('GNU compiler is required to build generated headers')
    source = tmp_path / ('probe.' + language)
    source.write_text('''#include <assert.h>
#define MAVLINK_USE_CONVENIENCE_FUNCTIONS
#include "mavlink_types.h"
static mavlink_system_t mavlink_system = {42, 11, };
#define MAVLINK_ASSERT(x) assert(x)
static void comm_send_ch(mavlink_channel_t chan, uint8_t c);
static mavlink_message_t last_msg;
#include "dialect/mavlink.h"
#include "dialect/testsuite.h"

static void comm_send_ch(mavlink_channel_t chan, uint8_t c)
{
    mavlink_status_t status;
    mavlink_parse_char(chan, c, &last_msg, &status);
}

int main(void)
{
    if (PROBE_STATE_ON != 1) return 1;
    if (mavlink_get_msg_entry(MAVLINK_MSG_ID_PROBE) == NULL) return 2;
    if (mavlink_get_msg_entry(0) != NULL) return 3;
    mavlink_test_all(mavlink_system.sysid, mavlink_system.compid, &last_msg);
    return 0;
}
''')
    binary = tmp_path / 'probe'
    build = subprocess.run([compiler, '-std=c99' if language == 'c' else '-std=c++11',
                            '-Wall', '-Werror', '-Wno-address-of-packed-member',
                            '-I' + str(output), str(source), '-o', str(binary)],
                           text=True, capture_output=True, timeout=60)
    assert build.returncode == 0, build.stdout + build.stderr
    run = subprocess.run([str(binary)], text=True, capture_output=True, timeout=10)
    assert run.returncode == 0, run.stdout + run.stderr
