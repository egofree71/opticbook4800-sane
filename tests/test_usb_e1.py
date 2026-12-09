# SPDX-License-Identifier: GPL-2.0-or-later

"""Actual E1 preparation over the recording libusb fake (no hardware)."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class E1Tests(unittest.TestCase):
    def test_standard_e1_admission_and_transfer_failures(self):
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / 'e1-core'
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                            '-DOPTICBOOK4800_ENABLE_SCAN300_USB',
                            '-I', str(ROOT / 'tests/usb'),
                            str(ROOT / 'tests/usb/e1_core_harness.cpp'),
                            str(ROOT / 'tests/usb/mock_libusb_e1.cpp'),
                            str(BACKEND / 'opticbook4800_e1_core.cpp'),
                            str(BACKEND / 'opticbook4800_usb_transport.cpp'),
                            '-pthread', '-o', str(binary)],
                           check=True, capture_output=True, text=True)
            for scenario, success, writes in (
                ('auto_cold', True, 4), ('auto_ready', True, 0),
                ('auto_unknown', False, 0), ('auto_write_error', False, 2),
                ('auto_ready_dirty', False, 0), ('auto_ready_wrong_afe', False, 0),
                ('auto_e1_legacy', False, 0),
                # Initial E1 classification does not inspect the entire
                # latch block; the later bounded referencing checks it.
                ('auto_latch_dirty', True, 0),
                ('auto_period_dirty_profile', False, 0),
                ('sdram_disable_error', False, 4), ('sdram_disable_mismatch', False, 4),
                ('sdram_refresh_error', False, 4), ('sdram_enable_error', False, 4),
                ('sdram_verify_mismatch', False, 4),
                ('bound_driver', False, 0), ('missing', False, 0),
                ('duplicate', False, 0), ('open_error', False, 0),
                ('wrong_home', False, 0), ('bad_marker', False, 0),
                ('first_read_error', False, 0),
            ):
                with self.subTest(scenario=scenario):
                    run = subprocess.run([str(binary)], capture_output=True, text=True,
                                         env=dict(os.environ, OB_E1_FAKE=scenario))
                    self.assertEqual(run.returncode, 0 if success else 1, run.stdout + run.stderr)
                    self.assertIn(f'writes={writes}', run.stderr)
                    self.assertIn('invalid=0', run.stderr)
                    self.assertIn('afe_data=0', run.stderr)
                    if scenario == 'auto_cold':
                        self.assertIn('core=2 sdram=3', run.stderr)
                    if scenario == 'open_error':
                        self.assertIn('USB access denied', run.stderr)
