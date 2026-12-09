# SPDX-License-Identifier: GPL-2.0-or-later

"""Observed OpticBook 4800 calibration arithmetic, independent of USB I/O.

These data-level equations matched three warm, 300-dpi reference calibration
recordings. They are *not* recovered vendor source or a safe way to program
scanner registers. In particular, behavior at zero/saturated white signal
and at other calibration row counts has not been characterized.
"""
from __future__ import annotations


FIXED_POINT_GAIN_ONE = 0x2000
LANE_TARGETS = (0x12000, 0x12600, 0x12F00)


def ranked_reference(samples: list[int] | tuple[int, ...]) -> int:
    """Floor mean of the 16 samples just below the 8 highest samples.

    Observed only with 32 dark samples or 48 bright samples. On the two
    observed row counts this equals the original [8:24] and [24:40]
    order-statistic windows respectively.
    """
    if (len(samples) not in (32, 48)
            or any(type(value) is not int or not 0 <= value <= 65535
                   for value in samples)):
        raise ValueError('Expected 32 or 48 unsigned 16-bit samples')
    ordered = sorted(samples)
    return sum(ordered[-24:-8]) // 16


def candidate_gain(white: int, lane: int) -> int:
    """Observed second-word candidate when the 16-bit result is in range.

    This fails closed on zero or overflowing gain instead of inventing a
    reference-specific clamp/fallback policy (not observed in the captures).
    """
    if type(white) is not int or not 0 < white <= 65535 or lane not in range(3):
        raise ValueError('Invalid white signal or lane')
    gain = (LANE_TARGETS[lane] * FIXED_POINT_GAIN_ONE) // white
    if gain > 65535:
        raise ValueError('Unobserved 16-bit gain overflow')
    return gain


def unfactored_gain_interval(gains: list[int], whites: list[int]) -> tuple[int, int]:
    """Intersect observed `gain=floor(C/white)` integer inequalities.

    A capture determines C within an interval; `C=T*0x2000` is a separate
    model assumption supported by SANE's gain convention, not the data alone.
    Return *only* aggregate bounds, no per-column values or device payloads.
    """
    if (not gains or len(gains) != len(whites)
            or any(type(g) is not int or not 0 <= g <= 65535 for g in gains)
            or any(type(w) is not int or not 0 < w <= 65535 for w in whites)):
        raise ValueError('Invalid or mismatched gain/white measurements')
    lo = max(g * w for g, w in zip(gains, whites))
    hi = min((g + 1) * w - 1 for g, w in zip(gains, whites))
    if lo > hi:
        raise ValueError('No common numerator explains the observations')
    return lo, hi


def candidate_factor_count(interval: tuple[int, int], factor: int = 0x2000) -> int:
    """Count multiples of a given factor inside an inclusive C interval."""
    lo, hi = interval
    if factor <= 0 or lo < 0 or hi < lo:
        raise ValueError('Invalid interval or factor')
    return hi // factor - (lo - 1) // factor
