# SPDX-License-Identifier: GPL-2.0-or-later

"""Verify the REG01-only post-calibration controller offline."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class CalibrationScanClearTests(unittest.TestCase):
    def test_exact_two_stage_transitions_and_fail_closed_usb(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-scan-clear-') as temporary:
            binary = Path(temporary) / 'test'
            command = [
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(BACKEND),
                str(BACKEND / 'opticbook4800_calibration_control.cpp'),
                str(BACKEND / 'opticbook4800.cpp'),
                str(ROOT / 'tests/sane/calibration_scan_clear.cpp'),
                '-o', str(binary),
            ]
            subprocess.run(command, check=True, capture_output=True, text=True)
            result = subprocess.run([str(binary)], check=True,
                                    capture_output=True, text=True)
            self.assertEqual(result.stdout.strip(), 'OPTICBOOK4800_SCAN_CLEAR_OK')


if __name__ == '__main__':
    unittest.main()
