# SPDX-License-Identifier: GPL-2.0-or-later

"""Literal known-answer and adversarial tests of calibration arithmetic."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests" / "reference"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))

from calibration_math import (LANE_TARGETS, candidate_factor_count,
                              candidate_gain, ranked_reference,
                              unfactored_gain_interval)


class CalibrationMathTests(unittest.TestCase):
    def test_known_dark_and_bright_rank_windows(self):
        self.assertEqual(ranked_reference(list(range(100, 132))), 115)
        self.assertEqual(ranked_reference(list(range(40000, 40048))), 40031)
        self.assertEqual(ranked_reference([0] * 32), 0)
        self.assertEqual(ranked_reference([65535] * 48), 65535)

    def test_reject_wrong_sample_count_or_values(self):
        for invalid in ([1] * 31, [2] * 49, [-1] + [1] * 31,
                        [1] * 47 + [65536], [True] * 32):
            with self.subTest(length=len(invalid)):
                with self.assertRaises(ValueError):
                    ranked_reference(invalid)

    def test_literal_gain_and_zero_overflow_controls(self):
        self.assertEqual(LANE_TARGETS, (0x12000, 0x12600, 0x12F00))
        self.assertEqual(candidate_gain(40031, 0), 15087)
        for white, lane in ((0, 0), (5000, 0), (65536, 0), (45000, 3)):
            with self.subTest(white=white, lane=lane):
                with self.assertRaises(ValueError):
                    candidate_gain(white, lane)

    def test_integer_bounds_do_not_prove_factorization(self):
        # For observed G=floor(C/W), C can take several integer values.
        self.assertEqual(unfactored_gain_interval([2, 4], [10, 5]), (20, 24))
        self.assertEqual(candidate_factor_count((20, 24), 4), 2)
        self.assertEqual(candidate_factor_count((20, 24), 8), 1)
        with self.assertRaises(ValueError):
            unfactored_gain_interval([1, 1], [5, 99])
        with self.assertRaises(ValueError):
            candidate_factor_count((2, 1))


if __name__ == '__main__':
    unittest.main()
