# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline regression for the bounded partial 300-dpi session setup."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ScanSetupTest(unittest.TestCase):
    def test_bounded_timing_and_initial_afe(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-scan300-setup-') as tmp:
            executable = Path(tmp) / 'scan_setup'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                str(ROOT / 'tests/sane/scan_setup.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_setup.cpp'),
                str(ROOT / 'sane/backend/opticbook4800/opticbook4800_afe_usb.cpp'),
                '-o', str(executable)
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], check=True,
                                    capture_output=True, text=True)
            self.assertIn('OPTICBOOK4800_SCAN_SETUP_OK', result.stdout)
