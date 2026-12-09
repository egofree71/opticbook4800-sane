# SPDX-License-Identifier: GPL-2.0-or-later

"""Compile the 300-dpi external AFE write reference without SANE or USB."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TestAfeReference(unittest.TestCase):
    def test_capture_evidence_cpp_without_usb(self):
        compiler = shutil.which('g++')
        if compiler is None:
            self.skipTest('g++ is not installed')
        with tempfile.TemporaryDirectory(prefix='opticbook-afe-evidence-') as tmp:
            executable = Path(tmp) / 'afe_reference'
            subprocess.run([
                compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(ROOT / 'sane/backend/opticbook4800'),
                str(ROOT / 'tests/sane/afe_reference.cpp'), '-o', str(executable),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], check=True,
                                    capture_output=True, text=True)
            self.assertEqual(result.stdout.strip(), 'OPTICBOOK4800_AFE_REFERENCE_OK')


if __name__ == '__main__':
    unittest.main()
