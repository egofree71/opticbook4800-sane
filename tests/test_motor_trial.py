# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline motor-table arithmetic tests."""
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
TABLE = ROOT / 'sane/backend/opticbook4800/opticbook4800_motor_tables.cpp'
DUMP = ROOT / 'tests/usb/motor_table_dump.cpp'


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler required')
class MotorTableTests(unittest.TestCase):
    @staticmethod
    def build(*sources, flags=()):
        work = tempfile.TemporaryDirectory()
        binary = Path(work.name) / 'trial'
        subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        '-pedantic', *flags, *(str(x) for x in sources), '-o', str(binary)],
                       check=True, capture_output=True)
        return work, binary


    def test_1200_scan_curve_and_buffer_arithmetic(self):
        tmp, exe = self.build(TABLE, DUMP)
        with tmp:
            for cap, stepno, expected_lines, units in ((11000, 1, 134, 501),
                                                        (5500, 2, 72, 90)):
                with self.subTest(cap=cap):
                    data = subprocess.check_output([str(exe), f'slow{cap}'])
                    periods = struct.unpack('<1024H', data)
                    self.assertEqual(periods[0], 30864)
                    self.assertEqual(periods[-1], cap)
                    n = stepno * 4
                    # Recovered arithmetic (HARDWARE.md, SDRAM and flow control): FWDSTEP=128,
                    # STEPTIM=2, TGTIME=0, line period 11000.
                    lines = (sum(periods[:n]) + 128 * periods[n - 1] + 11000) // 11000
                    self.assertEqual(lines, expected_lines)
                    bpl = 30600 if cap == 11000 else 10200
                    self.assertEqual((lines * bpl + 8191) // 8192, units)
                    if cap == 11000:
                        self.assertEqual(units & 255, 0xf5)
                    else:
                        self.assertEqual((lines * 5712 + 8191) // 8192, 51)


if __name__ == '__main__':
    unittest.main()
