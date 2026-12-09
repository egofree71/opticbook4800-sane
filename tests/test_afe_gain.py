# SPDX-License-Identifier: GPL-2.0-or-later

"""Verify the USB-free AD9826-compatible gain reference."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class AfeGainTests(unittest.TestCase):
    def test_gain_reference(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-afe-gain-') as tmp:
            binary = Path(tmp) / 'test'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(BACKEND),
                str(BACKEND / 'opticbook4800_afe_gain.cpp'),
                str(ROOT / 'tests/sane/afe_gain.cpp'),
                '-o', str(binary),
            ], capture_output=True, text=True, check=True)
            result = subprocess.run([str(binary)], capture_output=True,
                                    text=True, check=True)
            self.assertEqual(result.stdout.strip(),
                             'OPTICBOOK4800_AFE_GAIN_REFERENCE_OK')


if __name__ == '__main__':
    unittest.main()
