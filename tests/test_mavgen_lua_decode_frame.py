"""Run the generated Lua mavlink_msgs.decode_frame() on MAVLink wire frames."""
import os
import struct
import subprocess
import sys

from tests.test_sysid32_generators import ROOT, XML, command_frames, frame, generate, lua_run


def lua_string(data):
    return '"' + ''.join('\\x%02x' % b for b in data) + '"'


def test_lua_decode_frame(tmp_path):
    modules = generate(tmp_path / 'modules', 'Lua')
    cases = []
    for packet in command_frames():
        incompat = packet[2] if packet[0] == 0xFD else 0
        sysid32 = incompat & 2
        offset = 5 + (4 if sysid32 else 1)
        source = struct.unpack_from('<I', packet, 5)[0] if sysid32 else packet[5]
        target = struct.unpack_from('<I', packet, offset + 4)[0] if incompat & 4 else None
        header_len = 10 + (3 if sysid32 else 0) + (4 if target is not None else 0)
        # the payload target_system keeps the wire byte, 255 for a target above 255
        cases.append('check_command(%s, %u, %s, %s, %u)' % (lua_string(packet), source,
                                                           'nil' if target is None else target,
                                                           'true' if incompat & 1 else 'false',
                                                           packet[header_len + 30]))
    bad_flag = frame(0x80, struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, 7, 250, 1), msgid=76, extra=152)
    script = ("package.path = %r .. '/?.lua;' .. package.path\n" % str(modules) + """
local mav = require('mavlink_msgs')
local msg_map = {[76] = 'COMMAND_LONG'}
-- an unsupported incompat flag with a valid CRC is rejected by the flag check alone
assert(mav.decode_frame(BAD_FLAG_FRAME, msg_map) == nil)

local function check_command(frame, source, target, signed, payload_target)
  local msg = assert(mav.decode_frame(frame, msg_map))
  -- Lua 5.3/5.4 integers are 64 bit here, ArduPilot's are 32 bit
  assert(msg.header.sysid == source and msg.command == 300 and msg.confirmation == 1)
  assert(msg.header.target_sysid == target)
  assert(msg.target_system == payload_target)
  assert(msg.target_component == 250)
  assert(msg.header.compid == 11 and msg.header.msgid == 76 and msg.header.protocol_version == 2)
  assert((msg.header.signature ~= nil) == signed)
  assert(msg.header.signature == nil or msg.header.signature == frame:sub(-13))
  assert(msg.header.incompat_flags == frame:byte(3))
  assert(msg.header.checksum == string.unpack('<I2', frame, signed and -15 or -2))
  -- bad flags, a bad checksum, a bad payload, bad lengths and an unknown message are rejected
  local function flip(i, x) return frame:sub(1, i - 1) .. string.char(frame:byte(i) ~ x) .. frame:sub(i + 1) end
  assert(mav.decode_frame(flip(#frame - (signed and 13 or 0), 1), msg_map) == nil)
  assert(mav.decode_frame(flip(#frame - (signed and 13 or 0) - 2, 1), msg_map) == nil)
  assert(mav.decode_frame(frame:sub(1, -2), msg_map) == nil)
  assert(mav.decode_frame(frame .. '\\0', msg_map) == nil)
  assert(mav.decode_frame(frame, {}) == nil)
  assert(mav.decode_frame('', msg_map) == nil)
  -- a message module without a crc extra cannot be checked
  local message_map = require('mavlink_msg_COMMAND_LONG')
  local crc_extra = message_map.crc_extra
  message_map.crc_extra = nil
  assert(mav.decode_frame(frame, msg_map) == nil)
  message_map.crc_extra = crc_extra
end
""" + '\n'.join(cases) + """
print('decode_frame ok')
""").replace('BAD_FLAG_FRAME', lua_string(bad_flag))
    lua_run(script)


def test_lua_decode_frame_truncated_and_v1(tmp_path):
    modules = generate(tmp_path / 'modules', 'Lua')
    # MAVLink 2 drops trailing zero bytes, the last field (confirmation) of this COMMAND_LONG is zero
    packet = frame(0, struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, 7, 250, 0).rstrip(b'\0'), msgid=76, extra=152)
    v1 = frame(0, struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, 7, 250, 1), msgid=76, extra=152, v1=True,
               seq=0x5A, compid=0x33)
    # a message ID above 255 with distinct, nonzero seq, compat flags and component ID; the trailing
    # zero bytes of the tune are trimmed
    tune = frame(0, (struct.pack('<BB30s', 7, 250, b'abc') + bytes(200)).rstrip(b'\0'), msgid=258, extra=187,
                 seq=0x5A, compat=0x21, compid=0x33)
    current = frame(0, struct.pack('<H', 3), msgid=42, extra=28, seq=0x5A)
    lua_run("package.path = %r .. '/?.lua;' .. package.path\n" % str(modules) + """
local mav = require('mavlink_msgs')
local msg_map = {[76] = 'COMMAND_LONG', [258] = 'PLAY_TUNE'}
local msg = assert(mav.decode_frame(%s, msg_map))
assert(msg.header.payload_length == 32)
assert(msg.command == 300 and msg.confirmation == 0 and msg.target_component == 250)
msg = assert(mav.decode_frame(%s, msg_map))
assert(msg.header.protocol_version == 1 and msg.command == 300 and msg.confirmation == 1 and msg.header.sysid == 42)
assert(msg.header.seq == 0x5A and msg.header.compid == 0x33 and msg.header.msgid == 76)
-- a MAVLink 1 frame has no flags, they read as zero
assert(msg.header.incompat_flags == 0 and msg.header.compat_flags == 0 and msg.header.incompat_flags & 1 == 0)
-- the header fields of a MAVLink 2 frame with a message ID above 255
msg = assert(mav.decode_frame(%s, msg_map))
assert(msg.header.msgid == 258 and msg.header.seq == 0x5A and msg.header.compat_flags == 0x21 and msg.header.incompat_flags == 0)
assert(msg.header.sysid == 42 and msg.header.compid == 0x33 and msg.header.payload_length == 5)
assert(msg.target_system == 7 and msg.target_component == 250 and msg.tune == 'abc')
-- a payload field named like a header field does not replace it: MISSION_CURRENT has a seq field
msg = assert(mav.decode_frame(%s, {[42] = 'MISSION_CURRENT'}))
assert(msg.seq == 3 and msg.header.seq == 0x5A and msg.header.msgid == 42)
-- a msg_map entry for a different message with the same crc extra (28) is rejected
assert(mav.decode_frame(%s, {[42] = 'MISSION_SET_CURRENT'}) == nil)
-- a MAVLink 1 frame with an extra byte is rejected
assert(mav.decode_frame(%s, msg_map) == nil)
print('decode_frame truncated ok')
""" % (lua_string(packet), lua_string(v1), lua_string(tune), lua_string(current), lua_string(current),
   lua_string(v1 + b'\0')))


def mavgen_cli(output, *options):
    # the command line tool, so that the option is tested as it is used
    result = subprocess.run([sys.executable, str(ROOT / 'tools/mavgen.py'), '--lang=Lua', '--no-validate', *options,
                             '--output', str(output), str(XML)],
                            capture_output=True, text=True, env=dict(os.environ, PYTHONPATH=str(ROOT.parent)))
    assert result.returncode == 0, result.stdout + result.stderr
    return output


def test_lua_decode_frame_only_option(tmp_path):
    full = mavgen_cli(tmp_path / 'full' / 'modules')
    only = mavgen_cli(tmp_path / 'only' / 'modules', '--lua-decode-frame-only')
    # the message files are the same, mavlink_msgs.lua leaves out what is for the mavlink_message_t structure
    assert sorted(p.name for p in only.iterdir()) == sorted(p.name for p in full.iterdir())
    for message in full.glob('mavlink_msg_*.lua'):
        assert (only / message.name).read_text() == message.read_text()
    module = (only / 'mavlink_msgs.lua').read_text()
    for name in ('decode_frame', 'encode', 'get_msgid', 'generateCRC'):
        assert 'function mavlink_msgs.%s(' % name in module
    for name in ('decode', 'decode_header', 'sysid32_layout'):
        assert 'function mavlink_msgs.%s(' % name not in module
    command = next(command_frames())
    lua_run("package.path = %r .. '/?.lua;' .. package.path\n" % str(only) + """
local mav = require('mavlink_msgs')
local msg = assert(mav.decode_frame(%s, {[76] = 'COMMAND_LONG'}))
assert(msg.header.sysid == 42 and msg.command == 300)
assert(mav.decode == nil and mav.decode_header == nil)
local id, payload = mav.encode('COMMAND_LONG', {param1 = 1, param2 = 2, param3 = 3, param4 = 4, param5 = 5,
    param6 = 6, param7 = 7, command = 300, target_system = 7, target_component = 250, confirmation = 1})
assert(id == 76 and #payload == 33)
print('decode_frame only ok')
""" % lua_string(command))


def test_lua_rejects_a_field_named_header(tmp_path):
    xml = tmp_path / 'custom.xml'
    xml.write_text('''<?xml version="1.0"?>
<mavlink>
  <messages>
    <message id="60000" name="HEADER_FIELD">
      <description>A message with a field that decode_frame() uses for the frame header</description>
      <field type="uint8_t" name="header">A field named like the frame header</field>
    </message>
  </messages>
</mavlink>
''')
    result = subprocess.run([sys.executable, str(ROOT / 'tools/mavgen.py'), '--lang=Lua', '--wire-protocol=2.0',
                             '--no-validate', '--output', str(tmp_path / 'modules'), str(xml)],
                            capture_output=True, text=True, env=dict(os.environ, PYTHONPATH=str(ROOT.parent)))
    assert result.returncode != 0
    assert 'HEADER_FIELD has a field named header' in result.stderr


def test_lua_decode_frame_rejects_an_old_module_with_a_header_field(tmp_path):
    modules = generate(tmp_path / 'modules', 'Lua')
    # a message module from before the generator rejected a field named header
    (modules / 'mavlink_msg_HEADER_FIELD.lua').write_text('''local HEADER_FIELD = {}
HEADER_FIELD.id = 12345
HEADER_FIELD.crc_extra = 77
HEADER_FIELD.fields = {
             { "header", "<B" },
             }
return HEADER_FIELD
''')
    packet = frame(0, bytes([5]), msgid=12345, extra=77)
    lua_run("package.path = %r .. '/?.lua;' .. package.path\n" % str(modules) + """
local mav = require('mavlink_msgs')
assert(mav.decode_frame(%s, {[12345] = 'HEADER_FIELD'}) == nil)
print('decode_frame header field ok')
""" % lua_string(packet))
