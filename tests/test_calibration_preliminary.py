# SPDX-License-Identifier: GPL-2.0-or-later

"""Targeted tests for captured one-line AFE calibration USB building blocks."""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'
sys.path.insert(0, str(ROOT / "tests" / "reference"))
sys.path.insert(0, str(ROOT / 'tools'))


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class PreliminaryCalibrationTests(unittest.TestCase):
    def test_preliminary_geometry_and_afe_framing(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-prelim-') as tmp:
            binary = Path(tmp) / 'test'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(BACKEND),
                *(str(BACKEND / name) for name in (
                    'opticbook4800_acquisition.cpp',
                    'opticbook4800_calibration_usb.cpp',
                    'opticbook4800_afe_usb.cpp',
                )),
                str(ROOT / 'tests/sane/calibration_preliminary.cpp'),
                '-o', str(binary),
            ], capture_output=True, text=True, check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.strip(), 'OPTICBOOK4800_PRELIMINARY_AFE_OK')


if __name__ == '__main__':
    unittest.main()
