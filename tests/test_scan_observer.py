# SPDX-License-Identifier: GPL-2.0-or-later

"""Build and exercise the read-only scan-stage register observer offline."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class ScanObserverTests(unittest.TestCase):
    def test_read_only_scan_observer(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-scan300-observer-') as folder:
            binary = Path(folder) / 'observer'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(BACKEND),
                str(BACKEND / 'opticbook4800_scan_observer.cpp'),
                str(ROOT / 'tests/sane/scan_observer.cpp'),
                '-o', str(binary),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(binary)], check=True, capture_output=True,
                                    text=True)
            self.assertEqual(result.stdout.strip(),
                             'OPTICBOOK4800_SCAN_OBSERVER_OK')

    def test_observer_has_no_hardware_writer(self):
        source = (BACKEND / 'opticbook4800_scan_observer.cpp').read_text()
        for forbidden in ('libusb_', 'write_register', 'REG0F', 'SCANRESET', 'AGOHOME'):
            self.assertNotIn(forbidden, source)


if __name__ == '__main__':
    unittest.main()
