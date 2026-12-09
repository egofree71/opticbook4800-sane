# SPDX-License-Identifier: GPL-2.0-or-later

"""RGB 300-dpi path over a synthetic GL845 transport (offline only).

The public tests run the real candidate, stages, owner, calibration
workflow, AFE feedback and bounded port against a behavioural fake. They
check host-side order and fail-closed behaviour; they are not a hardware
validation. The capture-based comparison tests are not distributed.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'
sys.path.insert(0, str(ROOT / "tests" / "reference"))
sys.path.insert(0, str(ROOT / 'tools'))

from opticbook4800_sources import SOURCES  # noqa: E402


def build(test_source: str, output: Path) -> None:
    subprocess.run([
        'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-O1',
        str(ROOT / 'tests/sane' / test_source),
        *(str(BACKEND / name) for name in SOURCES),
        '-pthread', '-o', str(output),
    ], check=True, capture_output=True, text=True)


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class ScanPathTest(unittest.TestCase):
    def test_partial_platen(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-partial-') as tmp:
            exe = Path(tmp) / 'partial'
            build('partial_scan.cpp', exe)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=180)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn('PARTIAL_SCAN_OK', result.stdout)

    def test_complete_path_and_faults(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-rgb-path-') as tmp:
            exe = Path(tmp) / 'rgb_path'
            build('scan_path.cpp', exe)
            result = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
            self.assertIn('OPTICBOOK4800_SCAN_PATH_OK', result.stdout)

    def test_full_area_path_and_faults(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-full-rgb-path-') as tmp:
            exe = Path(tmp) / 'full_rgb_path'
            build('scan_full_path.cpp', exe)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr[-3000:])
            self.assertIn('OPTICBOOK4800_FULL_RGB_PATH_OFFLINE_OK', result.stdout)


if __name__ == '__main__':
    unittest.main()
