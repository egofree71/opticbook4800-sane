# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline independent oracle and streaming tests of the host-only transform."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler required')
class AdaptiveThresholdTest(unittest.TestCase):
    def test_streaming_oracle_and_memory(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-adaptive-') as tmp:
            exe = Path(tmp) / 'adaptive'
            subprocess.run(['g++', '-std=c++11', '-O2', '-Wall', '-Wextra', '-Werror',
                            '-pedantic', '-I', str(BACKEND),
                            str(ROOT / 'tests/sane/adaptive_threshold.cpp'),
                            str(BACKEND / 'opticbook4800_adaptive_threshold.cpp'),
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=120)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('ADAPTIVE_THRESHOLD_OK', result.stdout)
