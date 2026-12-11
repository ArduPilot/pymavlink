"""Run the generated Lua mavlink_msgs.decode_frame() on MAVLink wire frames."""
import struct

from tests.test_sysid32_generators import command_frames, frame, generate, lua_run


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
        cases.append('check_command(%s, %u, %s, %s)' % (lua_string(packet), source,
                                                       'nil' if target is None else target,
                                                       'true' if incompat & 1 else 'false'))
    lua_run("package.path = %r .. '/?.lua;' .. package.path\n" % str(modules) + """
local mav = require('mavlink_msgs')
local msg_map = {[76] = 'COMMAND_LONG'}

local function check_command(frame, source, target, signed)
  local msg = assert(mav.decode_frame(frame, msg_map))
  -- Lua 5.3/5.4 integers are 64 bit here, ArduPilot's are 32 bit
  assert(msg.sysid == source and msg.command == 300 and msg.confirmation == 1)
  assert(msg.target_sysid == target)
  assert(msg.target_component == 250)
  assert(msg.compid == 11 and msg.msgid == 76 and msg.protocol_version == 2)
  assert((msg.signature ~= nil) == signed)
  assert(msg.signature == nil or #msg.signature == 13)
  -- bad flags, a bad checksum, a bad payload, bad lengths and an unknown message are rejected
  local function flip(i, x) return frame:sub(1, i - 1) .. string.char(frame:byte(i) ~ x) .. frame:sub(i + 1) end
  assert(mav.decode_frame(flip(3, 0x80), msg_map) == nil)
  assert(mav.decode_frame(flip(#frame - (signed and 13 or 0), 1), msg_map) == nil)
  assert(mav.decode_frame(flip(#frame - (signed and 13 or 0) - 2, 1), msg_map) == nil)
  assert(mav.decode_frame(frame:sub(1, -2), msg_map) == nil)
  assert(mav.decode_frame(frame .. '\\0', msg_map) == nil)
  assert(mav.decode_frame(frame, {}) == nil)
  assert(mav.decode_frame('', msg_map) == nil)
end
""" + '\n'.join(cases) + """
print('decode_frame ok')
""")


def test_lua_decode_frame_truncated_and_v1(tmp_path):
    modules = generate(tmp_path / 'modules', 'Lua')
    # MAVLink 2 drops trailing zero bytes, the last field (confirmation) of this COMMAND_LONG is zero
    packet = frame(0, struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, 7, 250, 0).rstrip(b'\0'), msgid=76, extra=152)
    v1 = frame(0, struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, 7, 250, 1), msgid=76, extra=152, v1=True)
    lua_run("package.path = %r .. '/?.lua;' .. package.path\n" % str(modules) + """
local mav = require('mavlink_msgs')
local msg_map = {[76] = 'COMMAND_LONG'}
local msg = assert(mav.decode_frame(%s, msg_map))
assert(msg.payload_length == 32)
assert(msg.command == 300 and msg.confirmation == 0 and msg.target_component == 250)
msg = assert(mav.decode_frame(%s, msg_map))
assert(msg.protocol_version == 1 and msg.command == 300 and msg.confirmation == 1 and msg.sysid == 42)
print('decode_frame truncated ok')
""" % (lua_string(packet), lua_string(v1)))
