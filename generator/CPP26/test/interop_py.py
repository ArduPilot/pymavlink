#!/usr/bin/env python3
'''
Compares the C++26 library with pymavlink, in both directions, for every message of a dialect.

  1. The C++ side encodes random messages. pymavlink must decode each frame to the same field
     values, and must encode those values to the same bytes.
     Then the same as MAVLink 1 frames, for the messages with an ID that fits. pymavlink puts
     the extension fields into a MAVLink 1 frame, which the C library and the C++ side do not:
     there the bytes must be the same up to the end of the C++ frame's payload.
  2. pymavlink encodes random messages of its own, some of them as MAVLink 1 frames. The C++
     side must decode each frame to the same field values.
  3. The C++ side writes the messages of step 2 as JSON and as YAML (mav/text.hpp). The JSON
     must hold the values pymavlink sent; the YAML must read back as the same data as the JSON.
     Keys and passwords must be hidden where their values were not asked for.
     The YAML part needs PyYAML and is skipped without it.
  4. Signing. The C++ side signs random messages: pymavlink must accept each frame and, signing
     the same message with the same key, link ID and timestamp, must produce the same bytes.
     Then the rules of a receiver. Both sides sign, turn by turn, for many senders: new frames,
     frames with a timestamp that is not newer than the last one of their sender, accepted
     frames sent once more byte for byte (a replay attack), first frames of a sender that are
     up to a minute behind the receiver and ones that are further behind, damaged frames,
     frames signed with another key and unsigned ones. One pymavlink receiver and one C++
     receiver see them all in the same order; they must accept the same frames and end every
     step with the same timestamp. Every kind of frame must have come from both signers.

Usage: interop_py.py <interop_py program> <generated Python dialect module> [count per message]

The text form of a message is described in interop_py.cpp.
'''
import importlib.util
import json
import math
import random
import struct
import subprocess
import sys

try:
    import yaml
    YamlLoader = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)
except ImportError:
    yaml = None

# Values a float field can hold that are easy to write wrongly: not a number, infinite, and
# ones written with an exponent.
SPECIAL_FLOATS = [math.nan, math.inf, -math.inf, 1e10, -2.5e-7, 16777216.0, 3.4028234663852886e+38]
SPECIAL_DOUBLES = SPECIAL_FLOATS + [1e300, -4.9e-324, 0.1]

INT_RANGE = {
    'int8_t': (-2**7, 2**7 - 1), 'uint8_t': (0, 2**8 - 1), 'int16_t': (-2**15, 2**15 - 1), 'uint16_t': (0, 2**16 - 1),
    'int32_t': (-2**31, 2**31 - 1), 'uint32_t': (0, 2**32 - 1), 'int64_t': (-2**63, 2**63 - 1), 'uint64_t': (0, 2**64 - 1),
}


def load_dialect(path):
    spec = importlib.util.spec_from_file_location('dialect_under_test', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def text_of_value(ctype, length, value):
    '''one field in the text form'''
    if ctype == 'char':
        raw = value if isinstance(value, bytes) else value.encode('ascii')
        return 's' + raw.ljust(length, b'\0').hex()
    if length:
        return ','.join(text_of_value(ctype, 0, v) for v in value)
    if ctype == 'float':
        return 'f%08x' % struct.unpack('<I', struct.pack('<f', value))[0]
    if ctype == 'double':
        return 'd%016x' % struct.unpack('<Q', struct.pack('<d', value))[0]
    return '%d' % value


def text_of(cls, values):
    '''a message in the text form; `values` in the order of cls.fieldnames'''
    parts = [cls.msgname]
    for name, ctype, length, value in zip(cls.fieldnames, cls.fieldtypes, array_lengths_by_name(cls), values):
        parts.append('%s=%s' % (name, text_of_value(ctype, length, value)))
    return ' '.join(parts)


def array_lengths_by_name(cls):
    '''array lengths in the order of fieldnames (the class keeps them in wire order)'''
    by_name = dict(zip(cls.ordered_fieldnames, cls.array_lengths))
    return [by_name[name] for name in cls.fieldnames]


def random_scalar(rng, ctype):
    if rng.randrange(4) == 0:
        return 0
    if ctype in ('float', 'double'):
        if rng.randrange(8) == 0:
            return rng.choice(SPECIAL_FLOATS if ctype == 'float' else SPECIAL_DOUBLES)
        return rng.randrange(-100000, 100000) / 8
    low, high = INT_RANGE[ctype]
    return rng.randint(low, high) if rng.randrange(3) else rng.randint(max(low, -50), min(high, 50))


def random_values(rng, cls):
    values = []
    for name, ctype, length in zip(cls.fieldnames, cls.fieldtypes, array_lengths_by_name(cls)):
        if name == cls.target_system_fieldname:
            values.append(rng.choice([0, rng.randint(1, 255), rng.randint(1, 255), rng.randint(256, 2**32 - 1)]))
        elif ctype == 'char':
            values.append(bytes(rng.randint(32, 126) for _ in range(rng.randint(0, length))))
        elif length:
            filled = rng.randint(0, length)
            values.append([random_scalar(rng, ctype) for _ in range(filled)] + [0] * (length - filled))
        else:
            values.append(random_scalar(rng, ctype))
    return values


def as_float32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def json_of_value(ctype, length, value):
    '''what a field must read back as from the JSON written by the C++ side'''
    if ctype == 'char':
        return value.decode('ascii')
    if length:
        return [json_of_value(ctype, 0, v) for v in value]
    if ctype in ('float', 'double'):
        return value if math.isfinite(value) else None
    return value


def round_floats(ctype, value):
    '''a float field is written with the digits a 32-bit float needs; compare it as one'''
    if isinstance(value, list):
        return [round_floats(ctype, v) for v in value]
    if ctype == 'float' and isinstance(value, (int, float)):
        return as_float32(value)
    return value


def without_nan(value):
    '''YAML can write "not a number" and infinity, JSON writes null for them'''
    if isinstance(value, dict):
        return {key: without_nan(v) for key, v in value.items()}
    if isinstance(value, list):
        return [without_nan(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


# Fields that hold a key or a password. Their value is written only on request: here in the
# JSON with numbers, and not in the JSON with names or in the YAML.
SECRET_FIELDS = {'key', 'passkey', 'password', 'secret_key', 'pin', 'new_pin', 'puk', 'new_puk'}
SECRET_PLACEHOLDER = '<secret>'


def check_text(cls, values, block, fail):
    '''one message in the three text forms, against the values that were sent'''
    parts = block.split('\n', 2)
    if len(parts) != 3:
        return fail(cls.msgname, 'no text for the message')
    numbers_line, names_line, yaml_text = parts
    lengths = array_lengths_by_name(cls)
    expected = {name: round_floats(ctype, json_of_value(ctype, length, value))
                for name, ctype, length, value in zip(cls.fieldnames, cls.fieldtypes, lengths, values)}
    try:
        numbers = json.loads(numbers_line)
        names = json.loads(names_line)
    except ValueError as error:
        return fail(cls.msgname, 'not valid JSON: %s\n  %s' % (error, numbers_line))
    if list(numbers) != [cls.msgname] or list(numbers[cls.msgname]) != list(cls.fieldnames):
        return fail(cls.msgname, 'JSON has other names, or another order, than the message\n  %s' % numbers_line)
    seen = {name: round_floats(ctype, numbers[cls.msgname][name]) for name, ctype in zip(cls.fieldnames, cls.fieldtypes)}
    if seen != expected:
        return fail(cls.msgname, 'JSON holds other values\n  sent: %s\n  JSON: %s' % (expected, numbers_line))
    if list(names) != [cls.msgname] or list(names[cls.msgname]) != list(cls.fieldnames):
        return fail(cls.msgname, 'JSON with names has other fields\n  %s' % names_line)
    for name, value in names[cls.msgname].items():
        number = numbers[cls.msgname][name]
        if (value == SECRET_PLACEHOLDER) != (name in SECRET_FIELDS):
            return fail(cls.msgname, 'field %s is %s\n  %s' % (
                name, 'a secret that is written out' if name in SECRET_FIELDS else 'hidden', names_line))
        if name in SECRET_FIELDS:
            continue
        # only a field that is one integer can change: to a name, or to a list of the names of bits
        if value != number and not (isinstance(number, int) and isinstance(value, (str, list))):
            return fail(cls.msgname, 'field %s differs between the two JSON forms\n  %s\n  %s' % (
                name, numbers_line, names_line))
    if yaml is not None:
        try:
            loaded = yaml.load(yaml_text, Loader=YamlLoader)
        except yaml.YAMLError as error:
            return fail(cls.msgname, 'not valid YAML: %s\n%s' % (error, yaml_text))
        if without_nan(loaded) != [names]:
            return fail(cls.msgname, 'YAML reads as other data than the JSON\n  JSON: %s\n  YAML: %s' % (names, loaded))
    return None


SIGNING_KEY = bytes(range(101, 133))
OTHER_KEY = bytes(range(1, 33))
ONE_MINUTE = 60 * 100 * 1000  # in the 10 microsecond units of the signing timestamp


def check_signing_from_cpp(tool, dialect, count, fail):
    '''frames signed by the C++ side: pymavlink accepts them and signs to the same bytes'''
    link_id, first_timestamp = 7, 123456789012
    lines = subprocess.run([tool, 'sign', str(count), SIGNING_KEY.hex(), str(link_id), str(first_timestamp)],
                           check=True, capture_output=True, text=True).stdout.splitlines()
    for index, line in enumerate(lines):
        frame_hex, sequence, system, component, text = line.split(' ', 4)
        frame = bytes.fromhex(frame_hex)
        name = text.split(' ', 1)[0]
        receiver = dialect.MAVLink(None)
        receiver.signing.secret_key = SIGNING_KEY
        try:
            msg = receiver.decode(bytearray(frame))
        except dialect.MAVError as error:
            fail(name, 'pymavlink refused a frame signed by C++: %s' % error)
            continue
        if not msg.get_signed() or receiver.signing.goodsig_count != 1:
            fail(name, 'pymavlink did not see a good signature')
        if (msg.get_link_id(), receiver.signing.timestamp) != (link_id, first_timestamp + index):
            fail(name, 'pymavlink read another link ID or timestamp')
        sender = dialect.MAVLink(None, srcSystem=int(system), srcComponent=int(component))
        sender.seq = int(sequence)
        sender.signing.secret_key = SIGNING_KEY
        sender.signing.link_id = link_id
        sender.signing.timestamp = first_timestamp + index
        sender.signing.sign_outgoing = True
        again = msg.pack(sender)
        if again != frame:
            fail(name, 'pymavlink signs the same message differently\n  C++:    %s\n  Python: %s' % (frame_hex, again.hex()))
    return len(lines)


SIGNERS = ('pymavlink', 'C++')
KINDS = ('new', 'old timestamp', 'repeated', 'too old', 'damaged', 'other key', 'unsigned')


def check_signature_rules(tool, dialect, rng, steps, fail):
    '''frames signed by either side, good and bad, through one receiver on each side'''
    receiver_time = 500000000000
    receiver = dialect.MAVLink(None)
    receiver.signing.secret_key = SIGNING_KEY
    receiver.signing.timestamp = receiver_time
    classes = list(dialect.mavlink_map.values())
    cpp_signer = subprocess.Popen([tool, 'sign-lines'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def sign(signer, kind, system, component, link_id, timestamp):
        key = OTHER_KEY if kind == 'other key' else SIGNING_KEY
        sequence = rng.randint(0, 255)
        if signer == 'C++':
            cpp_signer.stdin.write('%s %d %d %d %d %d %d\n' % (
                '-' if kind == 'unsigned' else key.hex(), link_id, timestamp, system, component, sequence,
                rng.getrandbits(63)))
            cpp_signer.stdin.flush()
            return bytearray.fromhex(cpp_signer.stdout.readline().strip())
        cls = rng.choice(classes)
        sender = dialect.MAVLink(None, srcSystem=system, srcComponent=component)
        sender.seq = sequence
        sender.signing.secret_key = key
        sender.signing.link_id = link_id
        sender.signing.timestamp = timestamp
        sender.signing.sign_outgoing = kind != 'unsigned'
        return bytearray(cls(*random_values(rng, cls)).pack(sender))

    # Eight senders talk most of the time; the others join one by one while the receiver's
    # clock moves on, so that first frames keep coming.
    senders = [(rng.choice([rng.randint(1, 255), rng.randint(256, 2**32 - 1)]), rng.randint(1, 255), rng.randint(0, 255))
               for _ in range(40)]
    # How far behind the receiver the first frame of a sender is: a minute is allowed, more is not.
    lags = [0, 1, ONE_MINUTE - 1, ONE_MINUTE, ONE_MINUTE + 1, 10 * ONE_MINUTE, -5, -ONE_MINUTE]
    # Every one of them is tried once for each signer on a sender of its own, before the random steps.
    first_frames = [(signer, (2**31 + len(lags) * s + i, 1, i), lag)
                    for s, signer in enumerate(SIGNERS) for i, lag in enumerate(lags)]
    frames, signers, kinds, accepted, timestamps = [], [], [], [], []
    captured = []  # frames the receiver accepted, for an attacker to send again
    for _ in range(steps):
        signer = rng.choice(SIGNERS)
        kind = rng.choice(['new', 'new', 'new', 'old timestamp', 'repeated', 'damaged', 'other key', 'unsigned'])
        system, component, link_id = rng.choice(senders[:8] if rng.random() < 0.8 else senders)
        lag = rng.choice(lags)
        if first_frames:
            signer, (system, component, link_id), lag = first_frames.pop()
            kind = 'new'
        last = receiver.signing.stream_timestamps.get((link_id, system, component))
        if kind == 'repeated' and captured:
            signer, frame = rng.choice(captured)
        else:
            if kind == 'repeated':
                kind = 'new'
            if last is None:
                timestamp = receiver.signing.timestamp - lag
                if kind in ('new', 'old timestamp'):
                    kind = 'new' if lag <= ONE_MINUTE else 'too old'
            elif kind == 'old timestamp':
                timestamp = last - rng.choice([0, 0, 1, 1000])
            else:
                timestamp = last + rng.choice([1, 1, 2, 1000, 3 * ONE_MINUTE])
            frame = sign(signer, kind, system, component, link_id, timestamp)
            if kind == 'damaged':
                # anywhere in the signature block: link ID, timestamp or the hash itself
                frame[-rng.randint(1, 13)] ^= 1 << rng.randrange(8)
        try:
            receiver.decode(bytearray(frame))
            ok = True
        except dialect.MAVError:
            ok = False
        if ok and kind == 'new':
            captured.append((signer, bytes(frame)))
        frames.append(bytes(frame))
        signers.append(signer)
        kinds.append(kind)
        accepted.append(ok)
        timestamps.append(receiver.signing.timestamp)
    cpp_signer.stdin.close()
    cpp_signer.wait()

    lines = subprocess.run([tool, 'verify', SIGNING_KEY.hex(), '1', str(receiver_time)], check=True, capture_output=True,
                           text=True, input=''.join(frame.hex() + '\n' for frame in frames)).stdout.splitlines()
    if len(lines) != len(frames):
        fail('verify', '%d frames sent, %d lines back' % (len(frames), len(lines)))
    # what each receiver must say about each kind of frame; a damaged frame may also look old to the C++ one
    expected = {'new': True, 'old timestamp': False, 'repeated': False, 'too old': False, 'damaged': False,
                'other key': False, 'unsigned': False}
    allowed = {'new': {'good'}, 'old timestamp': {'replayed'}, 'repeated': {'replayed'}, 'too old': {'too_old'},
               'unsigned': {'unsigned_frame'}, 'damaged': {'bad', 'replayed', 'too_old'},
               'other key': {'bad', 'replayed', 'too_old'}}
    seen = {signer: dict.fromkeys(KINDS, 0) for signer in SIGNERS}
    for index, (line, signer, kind, ok, timestamp) in enumerate(zip(lines, signers, kinds, accepted, timestamps)):
        what = 'frame %d (%s, signed by %s)' % (index, kind, signer)
        status, cpp_timestamp = line.split(' ')
        seen[signer][kind] += 1
        if ok != expected[kind]:
            fail('verify', '%s: pymavlink %s it' % (what, 'accepted' if ok else 'refused'))
        elif status not in allowed[kind]:
            fail('verify', '%s: pymavlink %s it, C++ says %s' % (what, 'accepted' if ok else 'refused', status))
        elif int(cpp_timestamp) != timestamp:
            fail('verify', '%s: receiver timestamps differ, pymavlink %d, C++ %s' % (what, timestamp, cpp_timestamp))
    for signer in SIGNERS:
        for kind in KINDS:
            if seen[signer][kind] == 0:
                fail('verify', 'no %s frame signed by %s was tried' % (kind, signer))
    return seen


def main():
    tool, dialect_path = sys.argv[1], sys.argv[2]
    count = int(sys.argv[3]) if len(sys.argv) > 3 else 50
    dialect = load_dialect(dialect_path)
    failures = 0

    def fail(what, detail):
        nonlocal failures
        failures += 1
        if failures <= 10:
            print('FAIL %s: %s' % (what, detail))

    # 1. C++ encodes, pymavlink decodes and encodes again.
    emitted = subprocess.run([tool, 'emit', str(count)], check=True, capture_output=True, text=True).stdout.splitlines()
    for line in emitted:
        frame_hex, sequence, system, component, text = line.split(' ', 4)
        frame = bytes.fromhex(frame_hex)
        name = text.split(' ', 1)[0]
        receiver = dialect.MAVLink(None)
        try:
            msg = receiver.parse_char(frame)
        except dialect.MAVError as error:
            fail(name, 'pymavlink refused the frame: %s' % error)
            continue
        if msg is None or msg.get_type() != name:
            fail(name, 'pymavlink did not find the message in %s' % frame_hex)
            continue
        if (msg.get_seq(), msg.get_srcSystem(), msg.get_srcComponent()) != (int(sequence), int(system), int(component)):
            fail(name, 'pymavlink read another header')
        seen = text_of(type(msg), [getattr(msg, field) for field in msg.fieldnames])
        if seen != text:
            fail(name, 'pymavlink decoded other values\n  C++:    %s\n  Python: %s' % (text, seen))
            continue
        sender = dialect.MAVLink(None, srcSystem=int(system), srcComponent=int(component))
        sender.seq = int(sequence)
        again = msg.pack(sender)
        if again != frame:
            fail(name, 'pymavlink encodes the same values differently\n  C++:    %s\n  Python: %s' % (frame_hex, again.hex()))

    # The same as MAVLink 1.
    emitted_v1 = subprocess.run([tool, 'emit-v1', str(count)], check=True, capture_output=True,
                                text=True).stdout.splitlines()
    for line in emitted_v1:
        frame_hex, sequence, system, component, text = line.split(' ', 4)
        frame = bytes.fromhex(frame_hex)
        name = text.split(' ', 1)[0]
        try:
            msg = dialect.MAVLink(None).parse_char(frame)
        except dialect.MAVError as error:
            fail(name, 'pymavlink refused the MAVLink 1 frame: %s' % error)
            continue
        if msg is None or msg.get_type() != name or frame[0] != dialect.PROTOCOL_MARKER_V1:
            fail(name, 'pymavlink did not find the message in the MAVLink 1 frame %s' % frame_hex)
            continue
        if (msg.get_seq(), msg.get_srcSystem(), msg.get_srcComponent()) != (int(sequence), int(system), int(component)):
            fail(name, 'pymavlink read another header of a MAVLink 1 frame')
        seen = text_of(type(msg), [getattr(msg, field) for field in msg.fieldnames])
        if seen != text:
            fail(name, 'pymavlink decoded other values from MAVLink 1\n  C++:    %s\n  Python: %s' % (text, seen))
            continue
        sender = dialect.MAVLink(None, srcSystem=int(system), srcComponent=int(component))
        sender.seq = int(sequence)
        again = msg.pack(sender, force_mavlink1=True)
        payload_end = 6 + frame[1]
        if again[2:payload_end] != frame[2:payload_end] or (len(again) == len(frame) and again != frame):
            fail(name, 'pymavlink encodes the same values differently for MAVLink 1\n  C++:    %s\n  Python: %s' % (
                frame_hex, again.hex()))

    # 2. pymavlink encodes, C++ decodes. One frame in four of a message that fits is MAVLink 1.
    rng = random.Random(20261211)
    sent = []
    sent_v1 = 0
    for cls in dialect.mavlink_map.values():
        for n in range(count):
            values = random_values(rng, cls)
            v1 = cls.id <= 255 and n % 4 == 3
            if v1 and cls.target_system_fieldname is not None:
                values[cls.fieldnames.index(cls.target_system_fieldname)] %= 256
            sender = dialect.MAVLink(None, srcSystem=rng.choice([rng.randint(1, 255), rng.randint(256, 2**32 - 1)]),
                                     srcComponent=rng.randint(0, 255))
            sender.srcSystem = sender.srcSystem % 255 + 1 if v1 else sender.srcSystem
            sender.seq = rng.randint(0, 255)
            frame = cls(*values).pack(sender, force_mavlink1=v1)
            sent_v1 += v1
            sent.append((frame.hex(), '%d %d %d %s' % (sender.seq, sender.srcSystem, sender.srcComponent,
                                                      text_of(cls, values)), cls, values))
    frames = ''.join(frame_hex + '\n' for frame_hex, _, _, _ in sent)
    echoed = subprocess.run([tool, 'echo'], check=True, capture_output=True, text=True, input=frames).stdout.splitlines()
    if len(echoed) != len(sent):
        fail('echo', '%d frames sent, %d lines back' % (len(sent), len(echoed)))
    for (frame_hex, expected, _, _), seen in zip(sent, echoed):
        if seen != expected:
            fail(expected.split(' ')[3], 'C++ decoded other values from %s\n  Python: %s\n  C++:    %s' % (
                frame_hex, expected, seen))

    # 3. The same messages as text. Read as bytes: the output must be valid UTF-8 as it is.
    written = subprocess.run([tool, 'text'], check=True, capture_output=True, input=frames.encode('ascii')).stdout
    blocks = written.decode('utf-8').split('\n\n')[:-1]
    if len(blocks) != len(sent):
        fail('text', '%d frames sent, %d messages back' % (len(sent), len(blocks)))
    for (_, _, cls, values), block in zip(sent, blocks):
        check_text(cls, values, block, fail)

    print('pymavlink: %d message types; %d frames C++ to Python and back, %d frames Python to C++; %d failures' % (
        len(dialect.mavlink_map), len(emitted), len(sent), failures))
    print('pymavlink, MAVLink 1: %d frames C++ to Python and back, %d of the frames Python to C++; %d failures in all' % (
        len(emitted_v1), sent_v1, failures))
    print('text: %d messages as JSON against the values sent, %s; %d failures in all' % (
        len(blocks), 'as YAML against the JSON' if yaml is not None else 'YAML not checked (no PyYAML)', failures))

    # 4. Signing.
    signed = check_signing_from_cpp(tool, dialect, max(1, count // 10), fail)
    seen = check_signature_rules(tool, dialect, rng, 4000, fail)
    print('signing: %d frames signed by C++ accepted and signed alike by pymavlink; %d failures in all' % (signed, failures))
    for signer in SIGNERS:
        print('signing rules, both receivers on %d frames signed by %s: %s; %d failures in all' % (
            sum(seen[signer].values()), signer, ', '.join('%d %s' % (seen[signer][kind], kind) for kind in KINDS), failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
