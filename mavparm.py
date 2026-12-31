'''
module for loading/saving sets of mavlink parameters

Released under GNU GPL version 3 or later
'''
import fnmatch, math, time, struct
from pymavlink import mavutil

def parse_param_value(value):
    '''parse a parameter value, accepting decimal and signed hex forms'''
    if isinstance(value, str):
        text = value.strip()
        lowered = text.lower()
        if lowered.startswith(('0x', '-0x', '+0x')):
            return int(text, 16)
        return float(text)
    return float(value)

class MAVParmDict(dict):
    def __init__(self, *args):
        dict.__init__(self, args)
        # some parameters should not be loaded from files
        self.exclude_load = [
            'ARSPD_OFFSET',
            'CMD_INDEX',
            'CMD_TOTAL',
            'FENCE_TOTAL',
            'FORMAT_VERSION',
            'GND_ABS_PRESS',
            'GND_TEMP',
            'LOG_LASTFILE',
            'MIS_TOTAL',
            'SYSID_SW_MREV',
            'SYS_NUM_RESETS',
        ]
        self.mindelta = 0.000001


    def mavset(self, mav, name, value, retries=3, parm_type=None):
        '''set a parameter on a mavlink connection'''
        got_ack = False

        if parm_type is not None and parm_type != mavutil.mavlink.MAV_PARAM_TYPE_REAL32:
            # need to encode as a float for sending
            if parm_type == mavutil.mavlink.MAV_PARAM_TYPE_UINT8:
                vstr = struct.pack(">xxxB", int(value))
            elif parm_type == mavutil.mavlink.MAV_PARAM_TYPE_INT8:
                vstr = struct.pack(">xxxb", int(value))
            elif parm_type == mavutil.mavlink.MAV_PARAM_TYPE_UINT16:
                vstr = struct.pack(">xxH", int(value))
            elif parm_type == mavutil.mavlink.MAV_PARAM_TYPE_INT16:
                vstr = struct.pack(">xxh", int(value))
            elif parm_type == mavutil.mavlink.MAV_PARAM_TYPE_UINT32:
                vstr = struct.pack(">I", int(value))
            elif parm_type == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
                vstr = struct.pack(">i", int(value))
            else:
                print("can't send %s of type %u" % (name, parm_type))
                return False
            numeric_value, = struct.unpack(">f", vstr)
        else:
            numeric_value = parse_param_value(value)

        while retries > 0 and not got_ack:
            retries -= 1
            mav.param_set_send(name.upper(), numeric_value, parm_type=parm_type)
            tstart = time.monotonic()
            while time.monotonic() - tstart < 1:
                ack = mav.recv_match(type='PARAM_VALUE', blocking=False)
                if ack is None:
                    time.sleep(0.1)
                    continue
                if str(name).upper() == str(ack.param_id).upper():
                    got_ack = True
                    self.__setitem__(name, numeric_value)
                    break
        if not got_ack:
            print("timeout setting %s to %f" % (name, numeric_value))
            return False
        return True


    def save(self, filename, wildcard='*', verbose=False):
        '''save parameters to a file'''
        f = open(filename, mode='w', encoding='utf-8')
        k = list(self.keys())
        k.sort()
        count = 0
        for p in k:
            if p and fnmatch.fnmatch(str(p).upper(), wildcard.upper()):
                value = self.__getitem__(p)
                if isinstance(value, float):
                    f.write("%-16.16s %f\n" % (p, value))
                else:
                    f.write("%-16.16s %s\n" % (p, str(value)))
                count += 1
        f.close()
        if verbose:
            print("Saved %u parameters to %s" % (count, filename))


    def load(self, filename, wildcard='*', mav=None, check=True, use_excludes=True):
        '''load parameters from a file'''
        try:
            f = open(filename, mode='r', encoding='utf-8')
        except Exception as e:
            print("Failed to open file '%s': %s" % (filename, str(e)))
            return False
        count = 0
        changed = 0
        # decode the whole file first, a wrong byte must not stop an upload partway
        for line in f.readlines():
            # strip comments, which may be at the end of a line
            line = line.split('#')[0].strip()
            if not line:
                continue
            line = line.replace(',',' ')
            a = line.split()
            if len(a) != 2:
                print("Invalid line: %a" % line)
                continue
            # some parameters should not be loaded from files
            if use_excludes and a[0].upper() in [str(e).upper() for e in self.exclude_load]:
                continue
            if not fnmatch.fnmatch(a[0].upper(), wildcard.upper()):
                continue
            value = a[1].strip()
            try:
                numeric_value = parse_param_value(value)
                if not math.isfinite(numeric_value):
                    raise ValueError("non-finite parameter value")
                # parameters are sent as float32; reject values that
                # would overflow that encoding partway through an upload
                struct.pack('>f', float(numeric_value))
            except (ValueError, OverflowError):
                print("Invalid line: %a" % line)
                continue

            if mav is not None:
                if check:
                    if a[0] not in list(self.keys()):
                        print("Unknown parameter %a" % a[0])
                        continue
                    old_value = self.__getitem__(a[0])
                    if math.fabs(old_value - numeric_value) <= self.mindelta:
                        count += 1
                        continue
                    if self.mavset(mav, a[0], value):
                        print("changed %s from %f to %f" % (a[0], old_value, numeric_value))
                else:
                    print("set %s to %f" % (a[0], numeric_value))
                    self.mavset(mav, a[0], value)
                changed += 1
            else:
                self.__setitem__(a[0], numeric_value)
            count += 1
        f.close()
        if mav is not None:
            print("Loaded %u parameters from %s (changed %u)" % (count, filename, changed))
        else:
            print("Loaded %u parameters from %s" % (count, filename))
        return True

    def show_param_value(self, name, value):
        print("%-16.16s %s" % (name, value))

    def show(self, wildcard='*'):
        '''show parameters'''
        k = sorted(self.keys())
        for p in k:
            if fnmatch.fnmatch(str(p).upper(), wildcard.upper()):
                self.show_param_value(str(p), "%f" % self.get(p))

    def diff(self, filename, wildcard='*', use_excludes=True, use_tabs=False, show_only1=True, show_only2=True,
             header=False, value_info=None):
        '''show differences with another parameter file. The first value column
           comes from filename, the second from this parameter set.
           value_info, if given, is a callable(name, value) returning a string
           describing the meaning of the value, which is appended as a comment'''
        other = MAVParmDict()
        if not other.load(filename, use_excludes=use_excludes):
            return

        def info(k, label, value):
            '''return a comment fragment for the meaning of a value'''
            if value_info is None:
                return None
            s = value_info(k, value)
            if s is None:
                return None
            return "%s=%s" % (label, s)

        def comment(*parts):
            '''join value meanings into a trailing comment'''
            parts = [p for p in parts if p is not None]
            if not parts:
                return ""
            return " # %s" % " ".join(parts)

        if header:
            if use_tabs:
                print("%s\t%s\t%s" % ("PARAMETER", "FILE1", "FILE2"))
            else:
                print("%-16.16s %12s %12s" % ("PARAMETER", "FILE1", "FILE2"))
        keys = sorted(list(set(self.keys()).union(set(other.keys()))))
        for k in keys:
            if not fnmatch.fnmatch(str(k).upper(), wildcard.upper()):
                continue
            if not k in other:
                value = float(self[k])
                if show_only2:
                    print("%-16.16s              %12.4f%s" % (k, value, comment(info(k, "FILE2", value))))
            elif not k in self:
                if show_only1:
                    value = float(other[k])
                    print("%-16.16s %12.4f%s" % (k, value, comment(info(k, "FILE1", value))))
            elif abs(self[k] - other[k]) > self.mindelta:
                value = float(self[k])
                c = comment(info(k, "FILE1", float(other[k])), info(k, "FILE2", value))
                if use_tabs:
                    print("%s\t%.4f\t%.4f%s" % (k, other[k], value, c))
                else:
                    print("%-16.16s %12.4f %12.4f%s" % (k, other[k], value, c))
