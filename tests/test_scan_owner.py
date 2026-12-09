# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline regression for the partial, audit-gated RGB physical owner."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ScanOwnerTest(unittest.TestCase):
    def test_bounded_owner(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-rgb-owner-') as tmp:
            executable = Path(tmp) / 'rgb_owner'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                str(ROOT / 'tests/sane/scan_owner.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_owner.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_setup.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_observer.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_afe_usb.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_calibration_usb.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_acquisition.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_calibration.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_calibration_control.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_shading.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_shading_usb.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800.cpp'),
                '-o', str(executable)
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], check=True,
                                    capture_output=True, text=True)
            self.assertIn('OPTICBOOK4800_SCAN_OWNER_OK', result.stdout)
