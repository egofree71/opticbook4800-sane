# SPDX-License-Identifier: GPL-2.0-or-later

"""Compile the 300-dpi main-image bulk stream with synthetic USB only."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'sane/backend/opticbook4800'


class ScanCandidateTests(unittest.TestCase):
    def test_bulk_to_scan_session(self):
        compiler = shutil.which('g++')
        if compiler is None:
            self.skipTest('g++ unavailable')
        with tempfile.TemporaryDirectory(prefix='opticbook-scan-candidate-') as tmp:
            binary = Path(tmp) / 'scan_candidate_test'
            code = (
                SOURCE / 'opticbook4800_bulk_source.cpp',
                SOURCE / 'opticbook4800_acquisition.cpp',
                ROOT / 'tests/sane/bulk_source.cpp',
            )
            subprocess.run([compiler, '-std=c++11', '-Wall', '-Wextra',
                            '-Werror', '-pedantic', '-pthread',
                            '-I' + str(SOURCE), *(str(p) for p in code),
                            '-o', str(binary)],
                           capture_output=True, text=True, check=True)
            completed = subprocess.run([str(binary)], capture_output=True,
                                       text=True, check=True)
            self.assertEqual(completed.stdout.strip(),
                             'OPTICBOOK4800_BULK_SCAN_CANDIDATE_OK')


if __name__ == '__main__':
    unittest.main()
