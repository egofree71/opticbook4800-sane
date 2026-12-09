# SPDX-License-Identifier: GPL-2.0-or-later

"""Compare reconstructed C++ shading upload bytes to the retained Python oracle.

Deterministic synthetic inputs are used throughout.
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
from calibration_math import ranked_reference  # noqa: E402
from shading_layout import pack_ordinary_with_empty_slots  # noqa: E402
from tests.test_calibration_cpp import make_rows, python_reference, fnv1a  # noqa: E402


def reference_upload(raw: bytes, ordinary: bytes, width: int, rows: int) -> bytes:
    """Independent Python host-layout reference; not a hardware upload recipe."""
    lanes = width * 3
    payload = bytearray(pack_ordinary_with_empty_slots(ordinary))
    words = struct.unpack('<' + 'H' * (rows * lanes), raw)
    last_row = raw[-lanes * 2:]
    for pos in range(len(payload) // 4):
        if pos % 128 < 126:
            continue
        if pos < lanes:
            mean = ranked_reference(words[pos::lanes])
            struct.pack_into('<HH', payload, pos * 4, mean, 0)
        else:
            source = 4 * (pos - lanes)
            payload[pos * 4:pos * 4 + 4] = last_row[source:source + 4]
    return bytes(payload)


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class CalibrationPayloadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(prefix='opticbook-shading-payload-')
        cls.binary = Path(cls.directory.name) / 'payload'
        subprocess.run([
            'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
            '-I' + str(BACKEND),
            str(BACKEND / 'opticbook4800_shading.cpp'),
            str(ROOT / 'tests/sane/calibration_payload.cpp'),
            '-o', str(cls.binary),
        ], check=True, capture_output=True, text=True)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def run_cpp(self, stage: str, width: int, data: bytes, expected=None):
        process = subprocess.run([str(self.binary), stage, str(width)], input=data,
                                 capture_output=True, check=False)
        if expected is None:
            self.assertNotEqual(process.returncode, 0)
            return
        self.assertEqual(process.returncode, 0, process.stderr.decode(errors='replace'))
        self.assertEqual(tuple(map(int, process.stdout.split())), expected)

    def test_full_layout_and_padding_match_existing_python(self):
        for width in (1, 41, 42, 43, 85, 1342):
            with self.subTest(width=width):
                dark, dark_rows = make_rows(width, 32, True)
                bright, bright_rows = make_rows(width, 48, False)
                for stage, raw, ordinary, input_bytes, rows in (
                    ('dark', dark, python_reference(dark_rows), dark, 32),
                    ('bright', bright, python_reference(dark_rows, bright_rows),
                     dark + bright, 48),
                ):
                    payload = reference_upload(raw, ordinary, width, rows)
                    padded = payload + b'\x00' * (-len(payload) % 512)
                    self.run_cpp(stage, width, input_bytes,
                                 (len(payload), len(padded), fnv1a(payload), fnv1a(padded)))

    def test_short_frames_and_invalid_width_refused(self):
        dark, _ = make_rows(1, 32, True)
        bright, _ = make_rows(1, 48, False)
        self.run_cpp('dark', 1, dark[:-1])
        self.run_cpp('bright', 1, dark + bright[:-1])
        self.run_cpp('dark', 0, b'')
        self.run_cpp('unknown', 1, dark)


if __name__ == '__main__':
    unittest.main()
