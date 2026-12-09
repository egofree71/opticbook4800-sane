# SPDX-License-Identifier: GPL-2.0-or-later

"""Known-byte GL843-like record geometry without scanner access."""
import json
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests" / "reference"))
sys.path.insert(0, str(ROOT / 'tools'))

from shading_layout import (
    expected_shading_records, pack_ordinary_with_empty_slots,
    summarize_exceptional_slots, unpack_layout)


def known_ordinary(count):
    # Known-byte vector defined independently from the packing code.
    return b''.join(struct.pack('<I', i + 1) for i in range(count))


class ShadingLayoutTests(unittest.TestCase):
    def test_explicit_504_plus_8_byte_boundary_vector(self):
        for count, expected_length in ((1, 4), (125, 500), (126, 512),
                                       (127, 516), (252, 1024), (253, 1028)):
            with self.subTest(count=count):
                source = known_ordinary(count)
                packed = pack_ordinary_with_empty_slots(source)
                self.assertEqual(len(packed), expected_length)
                self.assertEqual(len(packed) // 4, expected_shading_records(count))
                restored, exceptions = unpack_layout(packed, count)
                self.assertEqual(restored, source)
                self.assertEqual(exceptions, b'\x00' * (expected_length - len(source)))
        example = pack_ordinary_with_empty_slots(known_ordinary(127))
        self.assertEqual(example[500:504], struct.pack('<I', 126))
        self.assertEqual(example[504:512], b'\x00' * 8)
        self.assertEqual(example[512:516], struct.pack('<I', 127))

    def test_unknown_slots_remain_unclassified_despite_nonzero_content(self):
        before = bytearray(pack_ordinary_with_empty_slots(known_ordinary(127)))
        after = bytearray(before)
        before[504:512] = struct.pack('<HHHH', 17, 0, 18, 0)
        after[504:512] = struct.pack('<HHHH', 50023, 0, 50024, 5)
        report = summarize_exceptional_slots(bytes(before), bytes(after), 127)
        self.assertEqual(report['ordinary_records'], 127)
        self.assertEqual(report['unclassified_records'], 2)
        self.assertEqual(report['unclassified_first_words_changed_between_uploads'], 2)
        self.assertEqual(report['first_upload_unclassified_nonzero_second_words'], 0)
        self.assertEqual(report['second_upload_unclassified_nonzero_second_words'], 1)
        self.assertFalse(report['hardware_treatment_of_unclassified_slots_proven'])
        self.assertNotIn('50023', json.dumps(report))

    def test_reject_malformed_geometry(self):
        for count in (0, -1):
            with self.assertRaises(ValueError):
                expected_shading_records(count)
        for payload in (b'', b'\x00', b'\x00' * 5):
            with self.assertRaises(ValueError):
                pack_ordinary_with_empty_slots(payload)
        with self.assertRaises(ValueError):
            unpack_layout(b'\x01' * 504, 126)
        with self.assertRaises(ValueError):
            unpack_layout(b'\x01' * 512, 127)

if __name__ == '__main__':
    unittest.main()
