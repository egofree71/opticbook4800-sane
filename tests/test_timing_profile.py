# SPDX-License-Identifier: GPL-2.0-or-later

"""Build and run the reusable OpticBook timing reference without SANE or USB."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class TestTimingProfile(unittest.TestCase):
    def test_offline_cpp_timing_reference(self):
        compiler = shutil.which("g++")
        if compiler is None:
            self.skipTest("g++ is not installed")
        with tempfile.TemporaryDirectory(prefix="opticbook-timing-") as directory:
            binary = Path(directory) / "timing_profile"
            command = [
                compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-I" + str(ROOT / "sane/backend/opticbook4800"),
                str(ROOT / "tests/sane/timing_profile.cpp"),
                "-o", str(binary),
            ]
            subprocess.run(command, check=True, capture_output=True, text=True)
            result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
            self.assertEqual(result.stdout.strip(), "OPTICBOOK4800_TIMING_PROFILE_OK")


if __name__ == "__main__":
    unittest.main()
