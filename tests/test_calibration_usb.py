# SPDX-License-Identifier: GPL-2.0-or-later

"""Compile the calibration AHB/bulk adapter with fake USB (no scanner access)."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class CalibrationUsbTests(unittest.TestCase):
    def compile_run(self, files, marker):
        with tempfile.TemporaryDirectory(prefix='opticbook-cal-usb-') as directory:
            output = Path(directory) / 'test'
            command = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                       '-I' + str(BACKEND), '-I' + str(ROOT / 'tests/usb'),
                       *(str(file) for file in files), '-o', str(output)]
            subprocess.run(command, check=True, capture_output=True, text=True)
            result = subprocess.run([str(output)], check=True, capture_output=True,
                                    text=True)
            self.assertEqual(result.stdout.strip(), marker)

    def test_calibration_usb_to_shading_capture(self):
        self.compile_run((
            BACKEND / 'opticbook4800_acquisition.cpp',
            BACKEND / 'opticbook4800_shading.cpp',
            BACKEND / 'opticbook4800_calibration_usb.cpp',
            ROOT / 'tests/sane/calibration_usb.cpp',
        ), 'OPTICBOOK4800_CALIBRATION_USB_OK')

if __name__ == '__main__':
    unittest.main()
