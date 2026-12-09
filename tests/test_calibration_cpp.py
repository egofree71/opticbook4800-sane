# SPDX-License-Identifier: GPL-2.0-or-later

"""Cross-check the C++ offline shading calculator against existing Python evidence.

No private capture, USB library, scanner, AHB command or register writer is used.
The Python oracle remains calibration_math.py + shading_layout.py.
"""

from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'
sys.path.insert(0, str(ROOT / "tests" / "reference"))
sys.path.insert(0, str(ROOT / 'tools'))
from calibration_math import candidate_gain, ranked_reference  # noqa: E402
from shading_layout import expected_shading_records  # noqa: E402


def make_rows(width: int, count: int, dark: bool) -> tuple[bytes, list[list[int]]]:
    """Deterministic, non-monotonic RGB rows, independent of the C++ algorithm."""
    lanes = width * 3
    rows = []
    for row in range(count):
        if dark:
            values = [100 + ((row * 509 + lane * 37 +
                              ((row + lane) % 13) * 111) % 1200)
                      for lane in range(lanes)]
        else:
            values = [23000 + ((row * 239 + lane * 83 +
                                (row ^ lane) * 3) % 14000)
                      for lane in range(lanes)]
        rows.append(values)
    return struct.pack('<' + 'H' * (count * lanes),
                       *(value for values in rows for value in values)), rows


def python_reference(dark_rows, bright_rows=None) -> bytes:
    lanes = len(dark_rows[0])
    dark = [ranked_reference([row[i] for row in dark_rows])
            for i in range(lanes)]
    if bright_rows is None:
        return b''.join(struct.pack('<HH', ref, 0x2000) for ref in dark)
    white = [ranked_reference([row[i] for row in bright_rows])
             for i in range(lanes)]
    return b''.join(struct.pack('<HH', dark[i], candidate_gain(white[i], i % 3))
                    for i in range(lanes))


def fnv1a(data: bytes) -> int:
    value = 14695981039346656037
    for byte in data:
        value = ((value ^ byte) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return value


@unittest.skipUnless(shutil.which('g++'), 'g++ required for C++ calibration reference')
class CalibrationCppTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(prefix='opticbook-calibration-')
        cls.binary = Path(cls.directory.name) / 'calibration_reference'
        subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                        '-I' + str(BACKEND),
                        str(BACKEND / 'opticbook4800_shading.cpp'),
                        str(ROOT / 'tests/sane/calibration_reference.cpp'),
                        '-o', str(cls.binary)], check=True, capture_output=True, text=True)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def run_cpp(self, stage: str, width: int, data: bytes, success=True):
        process = subprocess.run([str(self.binary), stage, str(width)], input=data,
                                 capture_output=True, check=False)
        self.assertEqual(process.returncode == 0, success,
                         process.stderr.decode(errors='replace'))
        if not success:
            return None
        count, special, checksum = map(int, process.stdout.split())
        return count, special, checksum

    def test_both_stages_match_python_oracle_at_126_plus_2_boundaries(self):
        for width in (1, 41, 42, 43, 85, 1342):
            with self.subTest(width=width):
                dark_raw, dark_rows = make_rows(width, 32, True)
                bright_raw, bright_rows = make_rows(width, 48, False)
                expected_special = expected_shading_records(width * 3) - width * 3
                expected_dark = (width * 3, expected_special,
                                 fnv1a(python_reference(dark_rows)))
                expected_bright = (width * 3, expected_special,
                                   fnv1a(python_reference(dark_rows, bright_rows)))
                self.assertEqual(self.run_cpp('dark', width, dark_raw), expected_dark)
                self.assertEqual(self.run_cpp('bright', width, dark_raw + bright_raw),
                                 expected_bright)

    def test_incomplete_or_excess_calibration_bytes_refused(self):
        dark, _ = make_rows(1, 32, True)
        bright, _ = make_rows(1, 48, False)
        for stage, payload in (('dark', dark[:-1]), ('dark', dark + b'\0'),
                               ('bright', dark + bright[:-1]),
                               ('bright', dark + bright + b'\0')):
            with self.subTest(stage=stage, size=len(payload)):
                self.run_cpp(stage, 1, payload, success=False)

    def test_zero_and_overflowing_white_signal_refused(self):
        dark, _ = make_rows(1, 32, True)
        self.run_cpp('bright', 1, dark + bytes(1 * 3 * 48 * 2), success=False)
        white_too_low = struct.pack('<' + 'H' * 144, *([5000] * 144))
        self.run_cpp('bright', 1, dark + white_too_low, success=False)

    def test_width_and_unrecognized_stage_refused(self):
        for width in (0, 10201):
            self.run_cpp('dark', width, b'', success=False)
        self.run_cpp('unsupported', 1, b'', success=False)


    def test_no_hardware_writer_or_usb_dependency(self):
        for stem in ('opticbook4800_shading.cpp',
                     'opticbook4800_shading.h'):
            content = (BACKEND / stem).read_text()
            for forbidden in ('#include <libusb', 'libusb_', 'bulk_out(',
                              'write_register(', 'SCANRESET', 'REG0F'):
                self.assertNotIn(forbidden, content)


if __name__ == '__main__':
    unittest.main()
