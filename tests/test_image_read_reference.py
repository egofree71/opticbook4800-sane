# SPDX-License-Identifier: GPL-2.0-or-later

"""Compile the non-executable 300-dpi image-read/SDRAM reference."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TestImageReadReference(unittest.TestCase):
    def test_cpp_capture_contract(self):
        compiler = shutil.which('g++')
        if compiler is None:
            self.skipTest('g++ is not installed')
        with tempfile.TemporaryDirectory(prefix='opticbook-image-read-') as directory:
            executable = Path(directory) / 'image_read_reference'
            subprocess.run([
                compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(ROOT / 'sane/backend/opticbook4800'),
                str(ROOT / 'tests/sane/image_read_reference.cpp'),
                '-o', str(executable),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], check=True,
                                    capture_output=True, text=True)
            self.assertEqual(result.stdout.strip(),
                             'OPTICBOOK4800_IMAGE_READ_REFERENCE_OK')


if __name__ == '__main__':
    unittest.main()
