# SPDX-License-Identifier: GPL-2.0-or-later

"""Compile the capture-derived, non-executable scan-start reference in isolation."""

from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TestScanStartReference(unittest.TestCase):
    def test_cpp_reference_without_usb(self):
        compiler = shutil.which('g++')
        if compiler is None:
            self.skipTest('g++ is not installed')
        with tempfile.TemporaryDirectory(prefix='opticbook-start-reference-') as tmp:
            executable = Path(tmp) / 'scan_start_reference'
            subprocess.run([
                compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(ROOT / 'sane/backend/opticbook4800'),
                str(ROOT / 'tests/sane/scan_start_reference.cpp'), '-o', str(executable),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], check=True,
                                    capture_output=True, text=True)
            self.assertEqual(result.stdout.strip(), 'OPTICBOOK4800_SCAN_START_REFERENCE_OK')



def maxwd(bytes_per_line, bank_kwords, banks):
    """Windows MAXWD arithmetic (docs/HARDWARE.md, SDRAM and flow control)."""
    return 4 * bank_kwords - 1 + bytes_per_line // (4 * banks)


def bufsel(bytes_per_line, lines=107):
    """Windows BUFSEL byte budget in 8192-byte units (107 lines at 300 dpi)."""
    return max(1, -(-lines * bytes_per_line // 8192))


def feed_split(steps, ramp=4):
    """Windows feed split: REG6A acceleration steps of 2*X, remainder FEEDL."""
    accel = min(steps // (2 * ramp), 255)
    return accel, max(1, steps - 2 * ramp * accel)


class TestDerivedFullPlatenGray(unittest.TestCase):
    """Independent arithmetic of kMainStart300MonoFull and the gray feed."""

    def test_memory_thresholds_reproduce_the_captures(self):
        # Observed (USB) main starts: crop RGB, full RGB, crop gray.
        self.assertEqual((maxwd(1342 * 3, 665, 6), bufsel(1342 * 3)), (0x0b0a, 0x35))
        self.assertEqual((maxwd(2550 * 3, 665, 6), bufsel(2550 * 3)), (0x0ba1, 0x64))
        self.assertEqual((maxwd(1342, 1996, 2), bufsel(1342)), (0x1fd6, 0x12))
        # Derived: full-platen gray.
        self.assertEqual((maxwd(2550, 1996, 2), bufsel(2550)), (0x206d, 0x22))

    def test_feed_split_and_lines(self):
        self.assertEqual(feed_split(5430), (255, 3390))     # observed crop RGB
        self.assertEqual(feed_split(398), (49, 6))          # observed full RGB
        # Observed (USB, 600 dpi): gray feeds 48 steps more, reads 24 lines fewer.
        self.assertEqual(feed_split(3778 + 2040 + 48), (255, 3826))
        self.assertEqual(4206 - 4182, 24)
        # Derived (300 dpi): 48 steps = the 6-line G offset at 2400 steps/inch.
        self.assertEqual(48, 6 * 2400 // 300)
        self.assertEqual(feed_split(398 + 48), (0x37, 6))
        self.assertEqual(3523 - 12, 0x0db7)

    def test_150_dpi_full_size(self):
        # Observed (USB, full-platen RGB 150 dpi, 2026-11-20).
        width = (2619 - 67) * 600 // 1200
        self.assertEqual(width, 1276)
        self.assertEqual(width * 3523 * 3, 13486044)
        self.assertEqual((maxwd(width * 3, 665, 6), bufsel(width * 3)), (0x0b02, 0x32))
        # Calibration thresholds observed with the captured-crop motion:
        # dark 9 and bright 39 buffer lines, 16-bit RGB lines.
        self.assertEqual(maxwd(width * 6, 665, 6), 0x0ba2)
        self.assertEqual((bufsel(width * 6, 9), bufsel(width * 6, 39)), (0x09, 0x25))
        self.assertEqual(feed_split(382), (0x2f, 6))
        self.assertEqual(4 * (width * 3 + 2 * (width * 3 // 126)), 15552)   # shading
        # Derived gray at 150 dpi.
        self.assertEqual((maxwd(width, 1996, 2), bufsel(width)), (0x1fce, 0x11))
        self.assertEqual(feed_split(382 + 48), (0x35, 6))
        self.assertEqual(width * 3511, 4480036)

    def test_600_dpi_full_size(self):
        # Observed (USB, full-platen RGB 600 dpi, 2026-11-20).
        width = (5214 - 114) * 1200 // 1200
        self.assertEqual(width, 5100)
        self.assertEqual(width * 7045 * 3, 107788500)
        # 91 buffer lines in the observed 600-dpi main starts.
        self.assertEqual((maxwd(width * 3, 665, 6), bufsel(width * 3, 91)), (0x0ce0, 0xaa))
        # Calibration: wide line 20..5214; dark 6 and bright 16 buffer lines.
        self.assertEqual((maxwd(5194 * 6, 665, 6), bufsel(5194 * 6, 6)), (0x0f75, 0x17))
        self.assertEqual(maxwd(width * 6, 665, 6), 0x0f5e)
        self.assertEqual((bufsel(width * 6, 6), bufsel(width * 6, 16)), (0x17, 0x3c))
        self.assertEqual(feed_split(654), (0x51, 6))
        self.assertEqual(4 * (width * 3 + 2 * (width * 3 // 126)), 62168)   # shading
        # Slow-curve caps: (LINESEL + 1) x LPERIOD x A / 2400.
        self.assertEqual((3 + 1) * 5500 * 600 // 2400, 5500)    # bright, LINESEL 3
        self.assertEqual((0 + 1) * 5500 * 600 // 2400, 1375)    # main, 600 lines/inch
        self.assertEqual((0 + 1) * 3500 * 300 // 2400, 437)     # main at 300 dpi
        # Derived gray at 600 dpi, with the gray-minus-color differences
        # observed in the 600-dpi cropped pair: +48 feed steps, -24 lines.
        self.assertEqual((maxwd(width, 1996, 2), bufsel(width, 91)), (0x21ac, 0x39))
        self.assertEqual(feed_split(654 + 48), (0x57, 6))
        self.assertEqual((7045 - 24, width * (7045 - 24)), (0x1b6d, 35807100))

    def test_100_dpi_full_size(self):
        # Observed (USB, full-size 100 dpi and the cold 100-dpi capture of
        # 2026-11-21): DPISET 400 on the 300-dpi window, LINCNT 3523.
        width = (2617 - 67) * 400 // 1200
        self.assertEqual(width, 850)
        self.assertEqual(width * 3523 * 3, 8983650)
        self.assertEqual((maxwd(width * 3, 665, 6), bufsel(width * 3)), (0x0acd, 0x22))
        # Calibration at DPISET 400: MAXWD 0x0B37, dark BUFSEL 6 (the 9
        # buffer lines of the 150-dpi dark stage), reads 850 x 6 x 32 / 48.
        self.assertEqual(maxwd(width * 6, 665, 6), 0x0b37)
        self.assertEqual(bufsel(width * 6, 9), 0x06)
        self.assertEqual((width * 6 * 32, width * 6 * 48), (163200, 244800))
        self.assertEqual(4 * (width * 3 + 2 * (width * 3 // 126)), 10360)   # shading
        # Bright curve: (LINESEL + 1) x LPERIOD x A / 2400 with LINESEL 0 and
        # A = 600; its plateau begins at index 90, STEPNO = 90 // 4 + 1.
        self.assertEqual((0 + 1) * 3500 * 600 // 2400, 875)
        self.assertEqual(90 // 4 + 1, 0x17)
        # Positioning: 322 steps observed; derived gray 48 steps further.
        self.assertEqual(feed_split(322), (0x28, 2))
        self.assertEqual(feed_split(322 + 48), (0x2e, 2))
        # Derived (observed values): positioning steps + 4 x bright STEPNO is
        # 414 for the full-area 300-, 150- and 100-dpi profiles, so the main
        # scan starts at the same place; the 100-dpi ramp is 76 steps longer.
        for steps, stepno in ((398, 0x04), (382, 0x08), (322, 0x17)):
            self.assertEqual(steps + 4 * stepno, 414)

    def test_1200_dpi_full_size(self):
        # RGB and gray observed in the two full-platen captures.
        width = 10408 - 208
        self.assertEqual(width, 10200)
        self.assertEqual((14040 + 48 + 5, width * 14093 * 3), (14093, 431245800))
        self.assertEqual((14040 + 5, width * 14045), (14045, 143259000))
        self.assertEqual((maxwd(width * 3, 665, 6), bufsel(width * 3, 134)),
                         (0x0f5e, 501))
        self.assertEqual(bufsel(width * 3, 134) & 255, 0xf5)
        self.assertEqual((maxwd(width, 1996, 2), bufsel(width, 72)), (0x242a, 90))
        self.assertEqual(feed_split(698), (0x57, 2))
        self.assertEqual(feed_split(742), (0x5c, 6))
        self.assertEqual((width * 6 * 32, width * 6 * 48), (1958400, 2937600))
        self.assertEqual(maxwd(width * 6, 665, 6), 0x1459)
        # Windows uses the requested image type's d=2 even while the
        # gray-request calibration reads RGB16 from six 665-Kword banks.
        self.assertEqual(maxwd(512 * 6, 665, 2), 0x0be3)
        self.assertEqual(maxwd(10388 * 6, 665, 2), 0x28d2)
        self.assertEqual(maxwd(width * 6, 665, 2), 0x2845)
        self.assertEqual((width * 3 + 2 * (width * 3 // 126)) * 4, 124336)
        self.assertEqual((124336 + 511) // 512 * 512, 124416)
        self.assertLessEqual(0x14000 + 124416, 0x68 * 2048)
        # HARDWARE.md line-period rule: Speed1 RGB LINESEL=1; mono=0.
        self.assertEqual(2 * 11000 * 1200 // 2400, 11000)
        self.assertEqual(1 * 11000 * 1200 // 2400, 5500)

    def test_600_sources_use_the_observed_and_derived_values(self):
        header = (ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_start_reference.h').read_text()
        for name, expected in (
                ('kMainStart600RgbFull{{', {0x04: 0x22, 0x20: 0xaa, 0x26: 0x1b, 0x27: 0x85,
                                            0x35: 0x00, 0x36: 0x0c, 0x37: 0xe0, 0xf8: 0x05}),
                ('kMainStart600MonoFull{{', {0x04: 0x2a, 0x20: 0x39, 0x26: 0x1b, 0x27: 0x6d,
                                             0x35: 0x00, 0x36: 0x21, 0x37: 0xac, 0xf8: 0x23})):
            block = header.split(name)[1].split('}};')[0]
            pairs = {int(a, 16): int(v, 16)
                     for a, v in re.findall(r'\{0x([0-9a-f]{2}), 0x([0-9a-f]{2})\}', block)}
            self.assertEqual(pairs, expected, name)
        self.assertIn('kMainStart600RgbFullFrame{5100, 7045, 3, 107788500}', header)
        self.assertIn('kMainStart600MonoFullFrame{5100, 7021, 1, 35807100}', header)
        # The writer now consumes the plan; custom_scan_plan.cpp checks the
        # actual computed bytes and feeds against these independent fixtures.

    def test_sources_use_the_derived_values(self):
        header = (ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_start_reference.h').read_text()
        block = header.split('kMainStart300MonoFull{{')[1].split('}};')[0]
        pairs = {int(a, 16): int(v, 16)
                 for a, v in re.findall(r'\{0x([0-9a-f]{2}), 0x([0-9a-f]{2})\}', block)}
        self.assertEqual(pairs, {0x04: 0x2a, 0x20: 0x22, 0x26: 0x0d, 0x27: 0xb7,
                                 0x35: 0x00, 0x36: 0x20, 0x37: 0x6d, 0xf8: 0x23})
        self.assertIn('kMainStart300MonoFullFrame{2550, 3511, 1, 8953050}', header)
        # The derived 300-gray values stay fixed as a calculation oracle.


if __name__ == '__main__':
    unittest.main()
