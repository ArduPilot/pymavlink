#!/usr/bin/env python3


"""
Unit tests for the mavparm library
"""

import contextlib
import io
import unittest
import os
import tempfile

from pymavlink import mavparm

class MAVParmDictTest(unittest.TestCase):

    """
    Class to test MAVParmDict
    """

    def __init__(self, *args, **kwargs):
        """Constructor, set up some data that is reused in many tests"""
        self.parms = mavparm.MAVParmDict()
        self.parms['AFS_ACTION'] = 42
        self.parms['PARAM1'] = 34.45
        self.parms['PARAM2'] = 0
        self.parms['PARAM3'] = -13.4
        super(MAVParmDictTest, self).__init__(*args, **kwargs)


    def test_dict(self):
        """Test simple dict operations"""
        self.parms['AFS_ACTION'] = 34
        
        assert self.parms['AFS_ACTION'] == 34
        assert self.parms['PARAM1'] == 34.45

    def test_saveload(self):
        """Test the saving and loading to file"""
        self.parms.save('prms.txt')
        assert os.path.isfile('prms.txt')
        
        newparms = mavparm.MAVParmDict()
        newparms.load('prms.txt')
        os.remove('prms.txt')
        
        assert newparms['AFS_ACTION'] == self.parms['AFS_ACTION']
        assert newparms['PARAM3'] == self.parms['PARAM3']
        
        
        
    def test_load_invalid_lines(self):
        """Invalid values are skipped, later parameters still load"""
        with tempfile.NamedTemporaryFile('w', suffix='.parm', delete=False) as f:
            f.write("GOOD_PARAM 1.5\n")
            f.write("BAD_PARAM notanumber\n")
            f.write("BAD_HEX 0xZZ\n")
            f.write("TOO_BIG 1e39\n")
            f.write("TOO_BIG_HEX 0x" + "f" * 32 + "\n")
            f.write("NOT_FINITE inf\n")
            f.write("LATER_PARAM 2.5\n")
            f.write("NEG_HEX -0x10\n")
            f.write("format_version 3\n")
            filename = f.name
        try:
            parms = mavparm.MAVParmDict()
            assert parms.load(filename)
        finally:
            os.remove(filename)

        assert parms['GOOD_PARAM'] == 1.5
        assert parms['LATER_PARAM'] == 2.5
        assert parms['NEG_HEX'] == -16
        assert 'BAD_PARAM' not in parms
        assert 'BAD_HEX' not in parms
        assert 'TOO_BIG' not in parms
        assert 'TOO_BIG_HEX' not in parms
        assert 'NOT_FINITE' not in parms
        assert 'format_version' not in parms

    def test_load_non_ascii_comments(self):
        """Test that UTF-8 comments can be loaded with any default encoding"""
        with tempfile.TemporaryDirectory() as tmpdir:
            filename = os.path.join(tmpdir, 'test.param')
            with open(filename, 'wb') as f:
                f.write('# 2号機 測定\nPARAM1 1.5 # 25°C\nPARAM2,2\n'.encode('utf-8'))

            newparms = mavparm.MAVParmDict()
            assert newparms.load(filename)
            assert dict(newparms) == {'PARAM1': 1.5, 'PARAM2': 2}

    def test_load_not_utf8(self):
        """Test that no parameter is loaded from a file that is not UTF-8"""
        with tempfile.TemporaryDirectory() as tmpdir:
            filename = os.path.join(tmpdir, 'test.param')
            with open(filename, 'wb') as f:
                f.write(b'PARAM1 1.5\n' * 10000 + b'# 25\xb0C\n')

            newparms = mavparm.MAVParmDict()
            with self.assertRaises(UnicodeDecodeError):
                newparms.load(filename)
            assert not newparms

    def test_load_skipped_lines(self):
        """Test that the warnings about lines that are not loaded can be printed"""
        # with mav, a name that is not in the parameters is skipped
        for line, mav in (('PARAM2 2 測定', None), ('PARAM2 2 測定', object()),
                          ('PARAM2 測定', None), ('測定 2', object())):
            with self.subTest(line=line, mav=mav), tempfile.TemporaryDirectory() as tmpdir:
                filename = os.path.join(tmpdir, 'test.param')
                with open(filename, 'wb') as f:
                    f.write(('PARAM1 1.5\n%s\n' % line).encode('utf-8'))

                newparms = mavparm.MAVParmDict()
                newparms['PARAM1'] = 1.5
                with contextlib.redirect_stdout(io.TextIOWrapper(io.BytesIO(), encoding='cp1252')):
                    assert newparms.load(filename, mav=mav)
                assert dict(newparms) == {'PARAM1': 1.5}

    def test_save_utf8(self):
        """Test that files are saved as UTF-8 with any default encoding"""
        with tempfile.TemporaryDirectory() as tmpdir:
            filename = os.path.join(tmpdir, 'test.param')
            parms = mavparm.MAVParmDict()
            parms['PARAM°1'] = 1.5
            parms.save(filename)
            with open(filename, 'rb') as f:
                assert f.read().split() == ['PARAM°1'.encode('utf-8'), b'1.500000']

    def test_showdiff(self):
        """Test show and diff functions"""
        self.parms.save('prms.txt')
        
        self.parms.show()
        
        self.parms.diff('prms.txt')
        
if __name__ == '__main__':
    unittest.main()
