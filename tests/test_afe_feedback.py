# SPDX-License-Identifier: GPL-2.0-or-later

"""Synthetic regressions of the RGB 300-dpi AFE feedback rule (offline)."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class AfeFeedbackTest(unittest.TestCase):
    def test_feedback_rule(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-afe-feedback-') as tmp:
            exe = Path(tmp) / 'afe_feedback'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                str(ROOT / 'tests/sane/afe_feedback.cpp'),
                str(BACKEND / 'opticbook4800_afe_feedback.cpp'),
                str(BACKEND / 'opticbook4800_afe_gain.cpp'),
                '-o', str(exe)
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
            self.assertIn('OPTICBOOK4800_AFE_FEEDBACK_OK', result.stdout)


if __name__ == '__main__':
    unittest.main()
