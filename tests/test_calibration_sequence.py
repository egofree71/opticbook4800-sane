# SPDX-License-Identifier: GPL-2.0-or-later

"""Verify the shading writer and captured dark/bright clear order."""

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
class CalibrationSequenceTests(unittest.TestCase):
    def test_two_shading_uploads_and_writer_guard(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-cal-sequence-') as temp:
            binary = Path(temp) / 'test'
            command = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                       '-I' + str(BACKEND),
                       *(str(BACKEND / name) for name in (
                           'opticbook4800_shading.cpp',
                           'opticbook4800_shading_usb.cpp',
                       )), str(ROOT / 'tests/sane/calibration_sequence.cpp'),
                       '-o', str(binary)]
            subprocess.run(command, capture_output=True, text=True, check=True)
            run = subprocess.run([str(binary)], capture_output=True, text=True,
                                 check=True)
            self.assertEqual(run.stdout.strip(), 'OPTICBOOK4800_CALIBRATION_SEQUENCE_OK')


if __name__ == '__main__':
    unittest.main()
