#!/usr/bin/env python3
'''
Checks of the C++26 generator that need no compiler.

  1. Secrets. The generator marks fields that hold keys and passwords by name (SECRET_FIELDS),
     because the XML does not say which they are. Here every array field of the given
     definitions whose name hints at a secret must be on that list, or on the list below of
     fields that were looked at and are not secret. A new field with such a name fails the
     check until somebody has decided where it belongs.
  2. Dialect names. A dialect whose file name cannot be a C++ namespace must be refused.

Usage: generator_checks.py <dir with the XML files>...
Needs pymavlink of this source tree on the Python path (run.sh sees to that).
'''
import glob
import os
import sys
import xml.etree.ElementTree as ET

from pymavlink.generator import mavgen_cpp26

# Parts of a field name that hint at a secret.
HINTS = ('pass', 'key', 'secret', 'pin', 'puk', 'token', 'credential', 'auth')

# Array fields with such a name that are not secret, and why.
NOT_SECRET = {
    # sent to everybody, that is its purpose
    ('OPEN_DRONE_ID_AUTHENTICATION', 'authentication_data'),
}


class Dialect:
    def __init__(self, basename):
        self.basename = basename


def main():
    failures = 0
    hinting = set()
    for directory in sys.argv[1:]:
        for path in sorted(glob.glob(os.path.join(directory, '*.xml'))):
            for message in ET.parse(path).getroot().iter('message'):
                for field in message.iter('field'):
                    name = field.get('name')
                    if '[' in field.get('type') and any(hint in name.lower() for hint in HINTS):
                        hinting.add((message.get('name'), name))
    for message, name in sorted(hinting):
        if name not in mavgen_cpp26.SECRET_FIELDS and (message, name) not in NOT_SECRET:
            failures += 1
            print('FAIL %s.%s: its name hints at a secret; add it to SECRET_FIELDS of mavgen_cpp26.py, or to '
                  'NOT_SECRET here' % (message, name))
    secret = sum(1 for _, name in hinting if name in mavgen_cpp26.SECRET_FIELDS)

    refused = ['shared', 'my-dialect', '2fast', 'class', 'two words', '', 'std', 'mav', 'mavlink']
    for basename in refused:
        try:
            mavgen_cpp26.check_dialect_names([Dialect(basename)])
        except ValueError:
            continue
        failures += 1
        print("FAIL a dialect called '%s' was not refused" % basename)
    mavgen_cpp26.check_dialect_names([Dialect('common'), Dialect('ASLUAV'), Dialect('my_dialect2'), Dialect('msg')])

    print('generator: %d array fields with a telling name, %d marked secret, the others reviewed; %d bad dialect '
          'names refused; %d failures' % (len(hinting), secret, len(refused), failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
