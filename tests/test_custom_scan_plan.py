# SPDX-License-Identifier: GPL-2.0-or-later

"""Pure custom-plan arithmetic and image processing; never accesses USB."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / "sane/backend/opticbook4800"


@unittest.skipUnless(shutil.which("g++"), "C++ compiler unavailable")
class CustomScanPlanTest(unittest.TestCase):
    def test_plan_and_image(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "custom_scan_plan"
            subprocess.run(
                ["g++", "-std=c++11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-pedantic", "-I", str(BACKEND),
                 str(ROOT / "tests/sane/custom_scan_plan.cpp"),
                 str(BACKEND / "opticbook4800_image_modes.cpp"),
                 "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

    def test_progressive_partition(self):
        # Independent audit regression: every integer dpi in both hardware modes.
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "progressive_partition"
            subprocess.run(
                ["g++", "-std=c++11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-pedantic", "-I", str(BACKEND),
                 str(ROOT / "tests/sane/progressive_partition.cpp"),
                 str(BACKEND / "opticbook4800_image_modes.cpp"),
                 "-o", str(exe)], check=True)
            result = subprocess.run([str(exe)], check=True, capture_output=True,
                                    text=True, timeout=180)
            self.assertIn("plans checked: 2202, failures: 0", result.stdout)
