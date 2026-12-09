# SPDX-License-Identifier: GPL-2.0-or-later

"""SANE backend `opticbook4800`: unit, gate and frontend integration tests.

Three levels, all offline (no scanner is ever opened):

1. unit: geometry and the SANE handle contract with fake acquirers
   (tests/sane/opticbook4800_sane_api_test.cpp);
2. build gates: the hardware backend needs the complete runtime and explicit
   hardware mode; the simulation build can never be the hardware one;
3. frontend integration: the SIMULATION build of libsane-opticbook4800.so.1
   is loaded by the system SANE `dll` meta-backend and driven by the real
   `scanimage` and by an XSane-like C frontend (tests/sane/xsane_like_frontend.c)
   over the synthetic GL845. Pixels are checked against an independent
   oracle of the synthetic image.

None of this is XSane itself or a physical validation.
"""
from pathlib import Path
import os
import math
import re
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'tests'))
import scanner_log  # noqa: E402
from opticbook4800_sources import SANE_SOURCES, SOURCES  # noqa: E402
BACKEND = ROOT / 'sane/backend/opticbook4800'
STANDALONE = ROOT / 'sane/standalone'
BACKEND_CPP = STANDALONE / 'opticbook4800_sane_backend.cpp'
SANE_UNITS = [str(ROOT / name) for name in SANE_SOURCES]
ACQUIRER_CPP = STANDALONE / 'opticbook4800_material_acquirer.cpp'
FLAGS = ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic']
MOCK = ['-I', str(ROOT / 'tests/usb')]
PATH_GATES = [
    '-DOPTICBOOK4800_ENABLE_SCAN300_USB',
    '-DOPTICBOOK4800_ENABLE_SCAN300_FULL_USB',
    '-DOPTICBOOK4800_ENABLE_LOCK_POSITION_USB',
    '-DOPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB']
SANE_GATE = ['-DOPTICBOOK4800_ENABLE_SANE_BACKEND_USB']
RECOVERY = ['-DOPTICBOOK4800_ENABLE_HOME_RECOVERY_USB']
SIMULATION = ['-DOPTICBOOK4800_SANE_BACKEND_SIMULATION', *RECOVERY]
HAVE_SANE_H = shutil.which('g++') and subprocess.run(
    ['g++', '-E', '-x', 'c++', '-'], input='#include <sane/sane.h>\n',
    text=True, capture_output=True).returncode == 0
W, H = 2550, 3510   # the Windows 8.5 x 11.7-inch page at 300 dpi


def oracle_crop(x0, y0, x1, y1):
    """Independent model: synthetic raw byte, then 0/6/12 lane registration."""
    out = bytearray()
    shifts = (0, 6, 12)
    for row in range(y0, y1):
        for x in range(x0, x1):
            for c in range(3):
                offset = (row + shifts[c]) * W * 3 + x * 3 + c
                out.append((offset * 7 + (offset >> 11)) & 0xff)
    return bytes(out)


def oracle_gray(x0, y0, x1, y1):
    """Hardware gray: one synthetic raw byte per pixel, no lane registration."""
    out = bytearray()
    for row in range(y0, y1):
        for x in range(x0, x1):
            offset = row * W + x
            out.append((offset * 7 + (offset >> 11)) & 0xff)
    return bytes(out)


def oracle_mode(x0, y0, x1, y1, mode, threshold=129):
    """Gray: the hardware gray frame; Lineart: SANE depth 1 (1 = black,
    MSB first, lines padded with white) of gray < threshold. Independent of
    the C++."""
    green = oracle_gray(x0, y0, x1, y1)
    width = x1 - x0
    if mode == 'Gray':
        return green
    out = bytearray()
    for row in range(y1 - y0):
        line = green[row * width:(row + 1) * width]
        for start in range(0, width, 8):
            bits = 0
            for bit, value in enumerate(line[start:start + 8]):
                if value < threshold:
                    bits |= 0x80 >> bit
            out.append(bits)
    return bytes(out)


def raw(offset):
    return (offset * 7 + (offset >> 11)) & 0xff


def oracle_resampled(x0, y0, x1, y1, dpi, gray):
    """100 or 200 dpi (independent model of the observed Windows rules),
    floored integer means:
    200 dpi: the aligned 300-dpi frame (lanes 0/6/12), rows then columns,
    per group of three samples a, b, c: (2a + b) // 3 and (b + 2c) // 3.
    100 dpi: the 850-column hardware frame (DPISET 400; lanes 0/6/12), rows
    only: (a + b + c) // 3."""
    width = 850 if dpi == 100 else W

    def source(row, x, c):
        if gray:
            return raw(row * width + x)
        return raw((row + 6 * c) * width * 3 + x * 3 + c)

    out = bytearray()
    for y in range(y0, y1):
        for x in range(x0, x1):
            for c in range(1 if gray else 3):
                if dpi == 100:
                    out.append(sum(source(3 * y + j, x, c) for j in range(3)) // 3)
                    continue

                def reduce(a, b, d, phase):
                    return (2 * a + b) // 3 if phase == 0 else (b + 2 * d) // 3
                gy, gx = 3 * (y // 2), 3 * (x // 2)
                column = [reduce(source(gy, gx + i, c), source(gy + 1, gx + i, c),
                                 source(gy + 2, gx + i, c), y % 2) for i in range(3)]
                out.append(reduce(*column, x % 2))
    return bytes(out)


def oracle_600(x0, y0, x1, y1, gray):
    """600 dpi (independent model): 5100-pixel raw lines, lanes 0/12/24."""
    width = 5100
    out = bytearray()
    for row in range(y0, y1):
        for x in range(x0, x1):
            if gray:
                out.append(raw(row * width + x))
                continue
            for c in range(3):
                out.append(raw((row + 12 * c) * width * 3 + x * 3 + c))
    return bytes(out)


def black_white(gray, width, height, threshold=129):
    """SANE depth 1 of an 8-bit gray image (1 = black, MSB first)."""
    out = bytearray()
    for row in range(height):
        line = gray[row * width:(row + 1) * width]
        for start in range(0, width, 8):
            bits = 0
            for bit, value in enumerate(line[start:start + 8]):
                if value < threshold:
                    bits |= 0x80 >> bit
            out.append(bits)
    return bytes(out)


def adaptive_oracle(gray, width, height, dpi):
    """Independent summed-area oracle with explicitly replicated borders."""
    radius = (round(3 * dpi / 25.4) | 1) // 2
    stride = (width + 7) // 8
    out = bytearray(stride * height)
    pw = width + 2*radius
    sums = [[0]*(pw+1)]
    squares = [[0]*(pw+1)]
    for y in range(-radius, height+radius):
        row, square = [0], [0]
        previous, previous_square = sums[-1], squares[-1]
        total = total_sq = 0
        for x in range(-radius, width+radius):
            g = gray[min(height-1,max(0,y))*width+min(width-1,max(0,x))]
            total += g
            total_sq += g*g
            row.append(total+previous[len(row)])
            square.append(total_sq+previous_square[len(square)])
        sums.append(row)
        squares.append(square)
    side = 2*radius+1
    n = side*side
    for y in range(height):
        for x in range(width):
            total = sums[y+side][x+side]-sums[y][x+side]-sums[y+side][x]+sums[y][x]
            sq = squares[y+side][x+side]-squares[y][x+side]-squares[y+side][x]+squares[y][x]
            mean = total/n
            stddev = math.sqrt(max(0, sq/n-mean*mean))
            g = gray[y*width+x]
            if g <= 53 or g <= mean*(1 + .20*(stddev/128 - 1)):
                out[y*stride+x//8] |= 0x80 >> (x % 8)
    return bytes(out)


def px(mm):
    return int(mm * 300 / 25.4 + 0.5)


def parse_pnm(data, magic=b'P6'):
    # scanimage: "P6\n# SANE data follows\n<w> <h>\n255\n"; P5 gray, P4 lineart
    # (PBM, no maximum value field).
    count = 3 if magic == b'P4' else 4
    fields, pos = [], 0
    while len(fields) < count:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    assert fields[0] == magic and (magic == b'P4' or fields[3] == b'255'), fields
    return int(fields[1]), int(fields[2]), data[pos + 1:]


class BackendLayoutTest(unittest.TestCase):
    def test_no_retired_genesys_source_tree(self):
        self.assertFalse((ROOT / 'sane/backend/genesys').exists())
        self.assertFalse((BACKEND / 'genesys').exists())


@unittest.skipUnless(shutil.which('g++') and HAVE_SANE_H, 'g++ and SANE headers required')
class SaneBackendUnitAndGateTest(unittest.TestCase):
    def test_persistent_libusb_presence_context(self):
        # The production poller is linked only to fake enumeration functions:
        # any open/claim/transfer dependency would fail to link.
        with tempfile.TemporaryDirectory(prefix='opticbook-presence-') as tmp:
            exe = Path(tmp) / 'presence'
            subprocess.run(['g++', *FLAGS, *MOCK, '-Wshadow', '-Wconversion',
                            '-Wsign-conversion',
                            str(ROOT / 'tests/usb/libusb_presence_harness.cpp'),
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe)], check=True, capture_output=True,
                                    text=True, timeout=10)
            self.assertIn('LIBUSB_PRESENCE_OK', result.stdout)

    def test_multiresolution_through_exported_backend(self):
        # The exact SANE path at all 15 resolution/mode combinations, including
        # warm transitions, preview/crop, cancellation and journalled faults.
        with tempfile.TemporaryDirectory(prefix='opticbook-dpi1200-') as tmp:
            root = Path(tmp)
            exe = root / 'dpi1200'
            subprocess.run(['g++', *FLAGS, '-O1', *MOCK, *PATH_GATES, *SIMULATION,
                            *SANE_UNITS,
                            str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                            str(ROOT / 'tests/sane/multiresolution_frontend.cpp'),
                            *(str(BACKEND / name) for name in SOURCES),
                            '-pthread', '-o', str(exe)], check=True,
                           capture_output=True, text=True)
            for scenario in ('all-modes', 'standby', 'standby-cold', 'standby-off-home', 'standby-origin',
                             'standby-e1-reads', *(f'standby-e1-fault-{i}' for i in range(17)),
                             'partial', 'calibration-reuse', 'custom', 'normal', 'fresh-warm', 'cancel', 'cancel-301', 'cancel-601', 'cancelled-frame-memory', 'main-disconnect',
                             'main-short', 'progressive', 'progressive-fault',
                             'adaptive-progressive', 'adaptive-progressive-fault', 'adaptive-crop-fault',
                             'adaptive-crop-cancel', 'adaptive-crop-success'):
                with self.subTest(scenario=scenario):
                    state = root / scenario
                    state.mkdir(mode=0o700)
                    traffic = state / 'transcript.txt'
                    result = subprocess.run([str(exe), str(state), scenario],
                                            env=dict(os.environ, OPTICBOOK4800_SIM_TRAFFIC_LOG=str(traffic)),
                                            capture_output=True, text=True, timeout=180)
                    self.assertEqual(result.returncode, 0, result.stderr[-5000:])
                    self.assertIn('MULTIRESOLUTION_FRONTEND_OK ' + scenario, result.stdout)
                    if scenario == 'all-modes':
                        # cancel-final baseline. Ordinary full calibration
                        # retains register/action fingerprints, except Speed2
                        # whose synthetic optical-black region was corrected.
                        # The warmed gray/B&W frames (3,6,9,12,15) use one direct
                        # feed, one shading upload and no calibration starts.
                        before = """1 504 8f39e021b1ef30e1 5467 2c2f9d34215c5970
2 530 91f1d32f8fb94247 5412 bda2e5856a9e7bff
3 530 91f1d32f8fb94247 5412 9be7b5b004194b17
4 502 9a51d0af339afdfb 5759 d1a537a81ec60f70
5 530 a84f3b2115f6ae47 5516 509023fca4087e95
6 530 a84f3b2115f6ae47 5516 fa2babf1748db46d
7 502 9a51d0af339afdfb 5759 d1a537a81ec60f70
8 530 a84f3b2115f6ae47 5516 509023fca4087e95
9 530 a84f3b2115f6ae47 5516 fa2babf1748db46d
10 504 708ce8ce79766cf3 7014 5b62b8398174580e
11 532 ab438c6bf1e9b112 5948 f678aa9836633bb5
12 532 ab438c6bf1e9b112 5948 98e09f877a28c9cd
13 502 ee26412e7db30dc1 12467 e8eb71adad871af5
14 530 6470b3c98e76d279 8118 e5f3d53eae343063
15 530 6470b3c98e76d279 8118 9c51855be1224e2b"""
                        actual = traffic.read_text().strip()
                        for old, new in zip(before.splitlines(), actual.splitlines()):
                            number = int(old.split()[0])
                            if number not in (3, 6, 9, 10, 11, 12, 15):
                                self.assertEqual(new.split()[:3], old.split()[:3])
                            self.assertLess(int(new.split()[3]), int(old.split()[3]))
                        # Exact new traffic, including intentionally changed
                        # read/pause counts. This is not physical validation.
                        expected = """1 504 8f39e021b1ef30e1 4738 570c4add6a3ccbf3
2 530 91f1d32f8fb94247 4683 4dc70dc47de120d8
3 308 16c6475dfe9071af 2474 06a040335a3beca4
4 502 9a51d0af339afdfb 5030 baedf1b532ccced1
5 530 a84f3b2115f6ae47 4787 1b0876d0650914fe
6 308 5e6bffa7f9ef99f2 2565 f70fb03193786a0f
7 502 9a51d0af339afdfb 5030 baedf1b532ccced1
8 530 a84f3b2115f6ae47 4787 1b0876d0650914fe
9 308 5e6bffa7f9ef99f2 2565 f70fb03193786a0f
10 504 a936d0eb1700b344 6285 416cb012f2a2f6f9
11 532 993a0db4f5dd4143 5219 ff4a71bfb3bb9486
12 310 45b684a14ec9f2b3 2975 430be2032941852b
13 502 ee26412e7db30dc1 11559 a3c06065f73a3a06
14 530 6470b3c98e76d279 7210 b11b3ad87d257104
15 308 4ba7123bd25a613b 4658 b5e4eda00bbe46ab"""
                        self.assertEqual(actual, expected)

    def test_early_cancel_worker_and_warm_restart(self):
        # Directly exercise the exported backend, without system libsane or
        # scanimage; failing libusb stubs make the executable offline-only.
        with tempfile.TemporaryDirectory(prefix='opticbook-cancel-worker-') as tmp:
            exe = Path(tmp) / 'cancel-worker'
            state = Path(tmp) / 'state'
            state.mkdir(mode=0o700)
            subprocess.run(['g++', *FLAGS, '-O1', *MOCK, *PATH_GATES, *SIMULATION,
                            *SANE_UNITS,
                            str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                            str(ROOT / 'tests/sane/early_cancel_frontend.cpp'),
                            *(str(BACKEND / name) for name in SOURCES),
                            '-pthread', '-o', str(exe)], check=True,
                           capture_output=True, text=True)
            # The cancellation notice is information: shown at console level 2.
            result = subprocess.run([str(exe), str(state)], capture_output=True,
                                    text=True, timeout=90,
                                    env=dict(os.environ, SANE_DEBUG_OPTICBOOK4800='2'))
            self.assertEqual(result.returncode, 0, result.stderr[-5000:])
            self.assertIn('EARLY_CANCEL_FRONTEND_OK', result.stdout)
            self.assertEqual(result.stderr.count('Cancellation requested; waiting'), 2,
                             result.stderr)
            self.assertNotIn('Cancellation requested; waiting', result.stdout)

    def test_lifecycle_allocation_failures_and_cancel_race_under_sanitizers(self):
        # Every sane_open() allocation fails in turn, the raw-frame reservation
        # fails before any USB request, and sane_cancel() races sane_close().
        # ASan/LSan/UBSan and TSan builds of the exported simulation backend.
        variants = (('asan', ['-fsanitize=address,undefined', '-fno-sanitize-recover=undefined']),
                    ('tsan', ['-fsanitize=thread']))
        with tempfile.TemporaryDirectory(prefix='opticbook-lifecycle-') as tmp:
            root = Path(tmp)
            for name, flags in variants:
                with self.subTest(sanitizer=name):
                    exe = root / ('lifecycle-' + name)
                    built = subprocess.run(
                        ['g++', *FLAGS, '-O1', '-g', *flags, *MOCK, *PATH_GATES, *SIMULATION,
                         *SANE_UNITS, str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                         str(ROOT / 'tests/sane/lifecycle_frontend.cpp'),
                         *(str(BACKEND / name) for name in SOURCES),
                         '-pthread', '-o', str(exe)], capture_output=True, text=True)
                    if built.returncode != 0 and 'cannot find' in built.stderr:
                        self.skipTest(name + ' runtime unavailable')
                    self.assertEqual(built.returncode, 0, built.stderr[-3000:])
                    state = root / ('state-' + name)
                    state.mkdir(mode=0o700)
                    result = subprocess.run([str(exe), str(state)], capture_output=True, text=True,
                                            timeout=300,
                                            env=dict(os.environ, TSAN_OPTIONS='halt_on_error=1'))
                    self.assertEqual(result.returncode, 0, result.stderr[-5000:])
                    self.assertIn('LIFECYCLE_FRONTEND_OK', result.stdout)
                    self.assertNotIn('Sanitizer', result.stderr)

    def test_interruption_and_retry_through_exported_backend(self):
        # No system SANE runtime needed: direct entry points, fake GL845 and
        # failing libusb stubs. Each powered fault uses a fresh process.
        with tempfile.TemporaryDirectory(prefix='opticbook-robustness-') as tmp:
            root = Path(tmp)
            exe = root / 'robustness'
            subprocess.run(['g++', *FLAGS, '-O1', *MOCK, *PATH_GATES, *SIMULATION,
                            *SANE_UNITS,
                            str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                            str(ROOT / 'tests/sane/robustness_frontend.cpp'),
                            *(str(BACKEND / name) for name in SOURCES),
                            '-pthread', '-o', str(exe)], check=True,
                           capture_output=True, text=True)

            def run(state, scenario):
                result = subprocess.run([str(exe), str(state), scenario],
                                        capture_output=True, text=True, timeout=90)
                self.assertEqual(result.returncode, 0, result.stderr[-5000:])
                self.assertIn('ROBUSTNESS_FRONTEND_OK ' + scenario, result.stdout)
                return result

            for scenario in ('preflight', 'busy', 'cal-bulk-fail',
                             'main-disconnect', 'main-short', 'return-fail',
                             'throw-logic', 'throw-int'):
                with self.subTest(scenario=scenario):
                    state = root / scenario
                    state.mkdir(mode=0o700)
                    result = run(state, scenario)
                    if scenario == 'preflight':
                        self.assertIn('previous session unchanged', result.stderr)
                    elif scenario != 'busy':
                        # A fresh synthetic controller is cold; old diagnostic history is irrelevant.
                        run(state, 'fresh-cold')

            state = root / 'killed'
            state.mkdir(mode=0o700)
            journal = state / 'scanner.log'
            with (root / 'kill.log').open('wb') as log:
                process = subprocess.Popen([str(exe), str(state), 'kill'],
                                           stdout=log, stderr=log)
                try:
                    deadline = time.monotonic() + 20
                    while (not journal.exists() or
                           'MAIN_SCAN_SENT' not in scanner_log.events(journal, strict=False)):
                        self.assertIsNone(process.poll(), 'worker exited before main transfer')
                        self.assertLess(time.monotonic(), deadline, 'worker did not reach main')
                        time.sleep(0.001)
                    process.kill()
                    process.wait(timeout=5)
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait(timeout=5)
            self.assertEqual(process.returncode, -9)
            self.assertEqual(scanner_log.events(journal)[-1], 'MAIN_SCAN_SENT')
            run(state, 'fresh-cold')

    def test_geometry_and_handle_contract(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-sane-api-') as tmp:
            exe = Path(tmp) / 'api'
            subprocess.run(['g++', *FLAGS, '-O1',
                            str(ROOT / 'tests/sane/opticbook4800_sane_api_test.cpp'),
                            str(STANDALONE / 'opticbook4800_sane_device.cpp'),
                            str(BACKEND / 'opticbook4800_adaptive_threshold.cpp'),
                            str(BACKEND / 'opticbook4800_image_modes.cpp'),
                            str(BACKEND / 'opticbook4800.cpp'),
                            '-pthread', '-o', str(exe)], check=True, capture_output=True,
                           text=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=120)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('OPTICBOOK4800_SANE_API_OK', result.stdout)

    def test_recovery_candidate_through_exported_backend(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-recovery-worker-') as tmp:
            root = Path(tmp)
            exe = root / 'recovery-worker'
            subprocess.run(['g++', *FLAGS, '-O1', *MOCK, *PATH_GATES, *SIMULATION,
                            *SANE_UNITS, str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                            str(ROOT / 'tests/sane/robustness_frontend.cpp'),
                            *(str(BACKEND / name) for name in SOURCES),
                            '-pthread', '-o', str(exe)], check=True, capture_output=True, text=True)
            for scenario in ('recovery', 'recovery-fail', 'recurrence', 'cold-home',
                             'no-history', 'corrupt-log', 'unavailable-log', 'rotate-log',
                             'fresh-warm', 'shallow-home', 'deep-count-fail'):
                with self.subTest(scenario=scenario):
                    state = root / scenario
                    state.mkdir(mode=0o700)
                    result = subprocess.run([str(exe), str(state), scenario], capture_output=True,
                                            text=True, timeout=90)
                    self.assertEqual(result.returncode, 0, result.stderr[-5000:])
                    self.assertIn('ROBUSTNESS_FRONTEND_OK ' + scenario, result.stdout)

    def test_retired_validation_build_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = subprocess.run(['g++', *FLAGS, *MOCK, *PATH_GATES, *SANE_GATE,
                                     *RECOVERY, '-DOPTICBOOK4800_SANE_RECOVERY_VALIDATION',
                                     '-c', str(BACKEND_CPP), '-o', str(Path(tmp) / 'backend.o')],
                                    capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('Historical probe modes are retired', result.stderr)

    def test_stationary_incident_and_standard_recovery(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            exe = root / 'trial'
            state = root / 'state'
            state.mkdir(mode=0o700)
            subprocess.run(['g++', *FLAGS, '-O1', *MOCK, *PATH_GATES, *SANE_GATE,
                            *RECOVERY, str(ROOT / 'tests/usb/recovery_validation_harness.cpp'),
                            str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                            *(str(BACKEND / name) for name in SOURCES), '-pthread',
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            for scenario in ('normal', 'shallow', 'power-cycle'):
                with self.subTest(scenario=scenario):
                    state = root / scenario
                    state.mkdir(mode=0o700)
                    result = subprocess.run([str(exe), str(state), scenario], capture_output=True,
                                            text=True, timeout=60)
                    self.assertEqual(result.returncode, 0, result.stderr[-4000:])
                    self.assertIn('STATIONARY_INCIDENT_RECOVERY_OFFLINE_OK', result.stdout)

    def test_build_gates(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-sane-gate-') as tmp:
            out = str(Path(tmp) / 'object.o')
            for macros, text in (
                    ([], 'Select the hardware or simulation'),
                    (PATH_GATES, 'Select the hardware or simulation'),
                    (PATH_GATES + SANE_GATE + SIMULATION, 'never be built with the hardware'),
                    (PATH_GATES + SANE_GATE, 'requires HOME recovery support'),
                    (SANE_GATE, 'enable all three capabilities'),
                    (PATH_GATES[:2] + SANE_GATE, 'enable all three capabilities')):
                denied = subprocess.run(['g++', *FLAGS, *MOCK, *macros, '-c', str(BACKEND_CPP),
                                         '-o', out], capture_output=True, text=True)
                self.assertNotEqual(denied.returncode, 0, macros)
                self.assertIn(text, denied.stderr, macros)
            # The hardware variant compiles (against the mock header here).
            built = subprocess.run(['g++', *FLAGS, '-fPIC', *MOCK, *PATH_GATES, *SANE_GATE, *RECOVERY,
                                    '-c', str(BACKEND_CPP), '-o', out],
                                   capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr)
            acquirer_out = str(Path(tmp) / 'acquirer.o')
            built = subprocess.run(['g++', *FLAGS, '-fPIC', *MOCK, *PATH_GATES, *SANE_GATE, *RECOVERY,
                                    '-c', str(ACQUIRER_CPP), '-o', acquirer_out],
                                   capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr)
            if shutil.which('nm'):
                entry = subprocess.check_output(['nm', '-C', out], text=True)
                acquirer = subprocess.check_output(['nm', '-C', acquirer_out], text=True)
                symbols = entry + acquirer
                self.assertIn('acquire_scan(', acquirer)
                undefined = [line for line in acquirer.splitlines() if ' U ' in line]
                self.assertTrue(any('acquire_scan(' in line for line in undefined),
                                'The acquirer must link, not contain, the runtime implementation')
                self.assertTrue(any('recover_home(' in line for line in undefined))
                undefined = [line for line in entry.splitlines() if ' U ' in line]
                self.assertTrue(any('Device::start()' in line for line in undefined),
                                'The SANE entry points must link the device implementation')
                self.assertTrue(any('MaterialAcquirer::acquire(' in line for line in undefined),
                                'The SANE entry points must link the shared acquisition policy')
                self.assertNotIn('acquire_scan(', entry)
                self.assertIn('recover_home(', symbols)
                self.assertNotIn('plan_home_recovery(', symbols)
                self.assertNotIn('verify_stationary_calibration(', symbols)
                for standalone in ('opticbook4800_scan_tool_main', 'Scan300StationaryProbe',
                                   'execute_probe(', 'run_probe(', 'execute_scan(',
                                   'run_scan(', 'save_aligned_ppm(', 'journal_status(',
                                   'reconcile_external_home(', 'execute_lock_only('):
                    self.assertNotIn(standalone, symbols, standalone)

    def test_production_units_link_the_shared_runtime(self):
        # Production SANE units carry no simulation or retired feature code.
        entry, acquirer = BACKEND_CPP.read_text(), ACQUIRER_CPP.read_text()
        for token in ('gl845sim', 'Gl845Sim', 'OPTICBOOK4800_SIM_',
                      'OPTICBOOK4800_ENABLE_EARLY_CANCEL_USB', 'OPTICBOOK4800_EARLY_CANCEL_REVIEWED',
                      'OPTICBOOK4800_EMBEDDED_RUNTIME'):
            self.assertNotIn(token, entry)
            self.assertNotIn(token, acquirer)
        self.assertNotIn('opticbook4800_scan300_probe.cpp', SOURCES)
        # The documented, physically validated optimization level.
        script = (ROOT / 'tools/build_sane_backend.sh').read_text()
        self.assertIn('-pedantic -O1 -fPIC -shared', script)
        self.assertNotIn('-O2', script)
        self.assertNotIn('--early-cancel', script)
        if not shutil.which('nm'):
            self.skipTest('nm required for the linked contract')
        # Linked contract of the compiled objects: the acquirer drives the
        # shared runtime and presents the frame; the runtime does not plan or
        # present (the resolution reaches it only through the immutable plan).
        with tempfile.TemporaryDirectory(prefix='opticbook-link-contract-') as tmp:
            symbols = {}
            for name, path in (('acquirer', ACQUIRER_CPP),
                               ('runtime', BACKEND / 'opticbook4800_scan_runtime.cpp'),
                               ('device', STANDALONE / 'opticbook4800_sane_device.cpp')):
                obj = str(Path(tmp) / (name + '.o'))
                subprocess.run(['g++', *FLAGS, *MOCK, *PATH_GATES, *SANE_GATE, *RECOVERY,
                                '-c', str(path), '-o', obj], check=True, capture_output=True)
                symbols[name] = subprocess.check_output(['nm', '-C', obj], text=True)
        undefined = {name: [line for line in text.splitlines() if ' U ' in line]
                     for name, text in symbols.items()}
        for needed in ('acquire_scan(', 'recover_home(', 'ScanPresentation::advance('):
            self.assertTrue(any(needed in line for line in undefined['acquirer']), needed)
        self.assertTrue(any(' T ' in line and 'acquire_scan(' in line
                            for line in symbols['runtime'].splitlines()))
        self.assertFalse(any('ScanPresentation::' in line for line in undefined['runtime']))
        # B&W is packed by the device after the crop; Color and Gray are not converted.
        self.assertTrue(any('pack_black_white_row(' in line for line in undefined['device']))

    def test_production_dependency_boundary(self):
        # Inspect actual preprocessor dependencies, including transitive
        # includes, for the standard hardware backend. The simulation-only
        # incident fixture and historical recovery planner are not production dependencies.
        sources = [*SANE_UNITS, *(str(BACKEND / name) for name in SOURCES)]
        deps = subprocess.check_output(['g++', '-std=c++11', '-MM', *MOCK,
                                        *PATH_GATES, *SANE_GATE, *RECOVERY,
                                        *sources], text=True)
        for token in deps.replace('\\\n', ' ').split():
            self.assertFalse(str(Path(token).resolve()).startswith(str(ROOT / 'tools') + '/'),
                             token)
        with tempfile.TemporaryDirectory(prefix='opticbook-port-boundary-') as tmp:
            if shutil.which('nm'):
                for name in ('opticbook4800_scan_usb_port', 'opticbook4800_scan_control'):
                    obj = str(Path(tmp) / (name + '.o'))
                    subprocess.run(['g++', *FLAGS, '-c', str(BACKEND / (name + '.cpp')),
                                    '-o', obj], check=True, capture_output=True, text=True)
                    symbols = subprocess.check_output(['nm', '-C', obj], text=True)
                    for method in ('enter_stationary_probe()', 'finish_stationary_probe()',
                                   'finish_calibration_position_probe()'):
                        self.assertNotIn(method, symbols)


@unittest.skipUnless(shutil.which('g++') and shutil.which('gcc') and HAVE_SANE_H and
                     shutil.which('scanimage'), 'SANE headers, libsane and scanimage required')
class SaneFrontendIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='opticbook-sane-frontend-')
        root = Path(cls.tmp.name)
        cls.lib = root / 'lib'
        cls.conf = root / 'conf'
        cls.lib.mkdir()
        cls.conf.mkdir()
        (cls.conf / 'dll.conf').write_text('opticbook4800\n')
        subprocess.run([
            'g++', *FLAGS, '-O1', '-fPIC', '-shared', '-fvisibility=hidden', *MOCK,
            *PATH_GATES, *SIMULATION, *SANE_UNITS,
            str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
            *(str(BACKEND / name) for name in SOURCES), '-pthread', '-Wl,--no-undefined',
            '-Wl,--version-script=' + str(STANDALONE / 'opticbook4800.exports'), '-Wl,-z,nodelete',
            '-o', str(cls.lib / 'libsane-opticbook4800.so.1')],
            check=True, capture_output=True, text=True)
        cls.frontend = root / 'xsane_like_frontend'
        subprocess.run(['gcc', '-std=c99', '-D_DEFAULT_SOURCE', '-Wall', '-Wextra', '-Werror',
                        str(ROOT / 'tests/sane/xsane_like_frontend.c'), '-lsane', '-o',
                        str(cls.frontend)], check=True, capture_output=True, text=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def environment(self, name, fault='', history='PROBE_DONE\n'):
        state = Path(self.tmp.name) / ('state-' + name)
        state.mkdir(mode=0o700)
        journal = state / 'scan300-trial.journal'
        journal.write_text(history)
        journal.chmod(0o600)
        library_path = os.pathsep.join(filter(None, (str(self.lib), os.getenv('LD_LIBRARY_PATH'))))
        env = dict(os.environ, SANE_CONFIG_DIR=str(self.conf), LD_LIBRARY_PATH=library_path,
                   OPTICBOOK4800_SIM_STATE_DIR=str(state),
                   OPTICBOOK4800_SIM_TRAFFIC_LOG=str(state / 'traffic'))
        if fault:
            env['OPTICBOOK4800_SIM_FAULT'] = fault
        return env, state

    def scanimage(self, env, *args):
        return subprocess.run(['scanimage', *args], env=env, capture_output=True,
                              timeout=600, cwd=self.tmp.name)

    def test_validation_campaign_frontend(self):
        # The DLL loader must select the explicit simulation model, never
        # an installed hardware backend. The harness checks before start.
        work = Path(self.tmp.name) / 'validation-campaign'
        work.mkdir(mode=0o700)
        library_path = os.pathsep.join(filter(None, (str(self.lib), os.getenv('LD_LIBRARY_PATH'))))
        env = dict(os.environ, LD_LIBRARY_PATH=library_path)
        result = subprocess.run([sys.executable, str(ROOT / 'tests/sane/validation_frontend.py'),
                                 str(self.lib / 'libsane-opticbook4800.so.1'), str(work), '--system-dll'],
                                env=env, capture_output=True, text=True, timeout=900)
        log = (work / 'native.log').read_text()
        self.assertEqual(result.returncode, 0, log[-5000:] + result.stderr)
        self.assertEqual(log.count('VALIDATION_STEP_OK '), 18)
        self.assertIn('VALIDATION_FRONTEND_OK', log)

    def test_validation_campaign_frontend_hangup(self):
        work = Path(self.tmp.name) / 'validation-hangup'
        work.mkdir(mode=0o700)
        library_path = os.pathsep.join(filter(None, (str(self.lib), os.getenv('LD_LIBRARY_PATH'))))
        env = dict(os.environ, LD_LIBRARY_PATH=library_path)
        result = subprocess.run([
            sys.executable, str(ROOT / 'tests/sane/validation_frontend.py'),
            str(self.lib / 'libsane-opticbook4800.so.1'), str(work),
            '--system-dll', '--hangup'], env=env, capture_output=True,
            text=True, timeout=60)
        log = (work / 'native.log').read_text()
        self.assertEqual(result.returncode, 0, log[-5000:] + result.stderr)
        self.assertIn('VALIDATION_HANGUP_OK', log)

    def test_listing_and_options(self):
        env, state = self.environment('list')
        listed = self.scanimage(env, '-L')
        self.assertIn(b"device `opticbook4800:opticbook4800' is a Plustek OpticBook 4800",
                      listed.stdout)
        env['SANE_DEBUG_OPTICBOOK4800'] = '3'
        listed_options = self.scanimage(env, '-d', 'opticbook4800', '-A')
        self.assertEqual(listed_options.returncode, 0, listed_options.stderr)
        self.assertNotIn(b'invalid option caps', listed_options.stderr)
        options = listed_options.stdout.decode()
        for text in ('--mode Color|Gray|Lineart [Color]', '--threshold 0..255 [inactive]',
                     '--adaptive-threshold[=(yes|no)] [inactive]',
                     '--resolution 100..1200dpi (in steps of 1) [300]', 
                     '--preview[=(yes|no)] [no]', '-l 0..215.9mm [0]', '-t 0..297.18mm [0]',
                     '-x 0..215.9mm [215.9]', '-y 0..297.18mm [297.18]'):
            self.assertIn(text, options)
        for name in ('standby-arm', 'standby-disarm'):
            self.assertRegex(options, r'(?m)^\s+--' + name + r' \[advanced\]\s*$')
        self.assertNotIn('standby-armed', options)
        self.assertFalse((state / 'traffic').exists(), 'option listing acquired a frame')
        self.assertNotIn(b'Standby live inspection', listed_options.stderr)
        # scanimage sends a null value for a BUTTON. -A prevents acquisition.
        disarmed = self.scanimage(env, '-d', 'opticbook4800', '--standby-disarm', '-A')
        self.assertEqual(disarmed.returncode, 0, disarmed.stderr)
        self.assertIn(b'Standby live inspection', disarmed.stderr)
        self.assertFalse((state / 'traffic').exists(), 'explicit disarm acquired a frame')

    def test_adaptive_threshold_via_loader(self):
        for dpi in (100, 150, 200, 300, 301, 600, 1200):
            with self.subTest(dpi=dpi):
                # Deliberately nonzero crop origin and width not divisible by
                # eight and with both physical extents above 12.7 mm.
                w, h = (dpi+1)//2+9, (dpi+1)//2+11
                args = ('-d', 'opticbook4800', '--format=pnm', '--resolution', str(dpi),
                        '-l', '7.2', '-t', '9.1', '-x', str(w*25.4/dpi),
                        '-y', str(h*25.4/dpi))
                env, gray_state = self.environment('adaptive-gray-%d' % dpi)
                result = self.scanimage(env, *args, '--mode', 'Gray')
                self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                width, height, gray = parse_pnm(result.stdout, b'P5')
                self.assertEqual((width, height), (w, h))
                env, adapt_state = self.environment('adaptive-bw-%d' % dpi)
                result = self.scanimage(env, *args, '--mode', 'Lineart',
                                        '--adaptive-threshold=yes')
                self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                self.assertEqual(parse_pnm(result.stdout, b'P4'),
                                 (width, height, adaptive_oracle(gray, width, height, dpi)))
                self.assertEqual((gray_state / 'traffic').read_text(),
                                 (adapt_state / 'traffic').read_text())
                self.assertEqual(scanner_log.events(adapt_state / 'scanner.log')[-1], 'SCAN_RESTED')
                # Manual is still an exact fixed comparison, even at custom dpi.
                for threshold in (0, 129, 255):
                    if dpi not in (301, 300):
                        break
                    env, _ = self.environment('manual-%d-%d' % (dpi, threshold))
                    result = self.scanimage(env, *args, '--mode', 'Lineart',
                                            '--adaptive-threshold=no', '--threshold', str(threshold))
                    self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                    self.assertEqual(parse_pnm(result.stdout, b'P4'),
                                     (width, height, black_white(gray, width, height, threshold)))

    def test_scanimage_crop_pixels_and_clean_stdout(self):
        env, state = self.environment('crop')
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm',
                                '-l', '10', '-t', '20', '-x', '50', '-y', '60')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        # Any backend report on stdout would corrupt this PNM.
        width, height, pixels = parse_pnm(result.stdout)
        x0, y0, x1, y1 = px(10), px(20), px(60), px(80)
        self.assertEqual((width, height), (x1 - x0, y1 - y0))
        self.assertEqual(pixels, oracle_crop(x0, y0, x1, y1))
        journal = scanner_log.events(state / 'scanner.log')
        for event in ('E1_APPLY', 'E1_READY', 'LOCK_HOMED', 'IMAGE_COMPLETE',
                      'HOME_IDLE_OBSERVED', 'SCAN_RESTED'):
            self.assertIn(event, journal)

    def test_gray_and_black_white_use_the_hardware_gray_acquisition(self):
        # Windows gray and B&W run the same gray acquisition (REG04=0x2A, gray
        # SDRAM layout); B&W is thresholded by the host. Here both modes
        # acquire the synthetic gray frame, with one traffic shared by both,
        # different from Color, and the same journal sequence as Color.
        x0, y0, x1, y1 = px(10), px(20), px(60), px(80)
        traffic, journals = {}, {}
        for mode, magic, extra in (('Color', b'P6', ()), ('Gray', b'P5', ()),
                                   ('Lineart', b'P4', ('--threshold', '100')),
                                   ('Lineart-default', b'P4', ())):
            with self.subTest(mode=mode):
                env, state = self.environment('mode-' + mode.replace(' & ', '-'))
                result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm',
                                        '--mode', mode.split('-')[0], *extra,
                                        '-l', '10', '-t', '20', '-x', '50', '-y', '60')
                self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                width, height, pixels = parse_pnm(result.stdout, magic)
                self.assertEqual((width, height), (x1 - x0, y1 - y0))
                if mode == 'Color':
                    expected = oracle_crop(x0, y0, x1, y1)
                elif mode == 'Gray':
                    expected = oracle_mode(x0, y0, x1, y1, 'Gray')
                else:
                    expected = oracle_mode(x0, y0, x1, y1, 'Lineart',
                                           100 if extra else 129)
                self.assertEqual(pixels, expected)
                journals[mode] = scanner_log.events(state / 'scanner.log')
                self.assertEqual(journals[mode][-1], 'SCAN_RESTED')
                traffic[mode] = [line.split()[1:] for line in
                                 (state / 'traffic').read_text().splitlines()]
        self.assertEqual(len(traffic['Color']), 1)
        self.assertNotEqual(traffic['Gray'], traffic['Color'])
        for mode in ('Lineart', 'Lineart-default'):
            self.assertEqual(traffic[mode], traffic['Gray'], mode)
        for mode in ('Gray', 'Lineart', 'Lineart-default'):
            self.assertEqual(journals[mode], journals['Color'], mode)
        # The threshold changes the image, not the acquisition.
        self.assertNotEqual(oracle_mode(x0, y0, x1, y1, 'Lineart', 100),
                            oracle_mode(x0, y0, x1, y1, 'Lineart', 129))

    def test_successive_gray_scans_reuse_the_rested_session(self):
        # A gray session rests with REG04=0x2A (Windows does the same); the
        # warm E1 reapplication must accept it and restore REG04=0x22. Color
        # after gray, in one process, is covered by test_xsane_like_session.
        env, state = self.environment('gray-batch')
        pattern = str(Path(self.tmp.name) / 'gray-batch-%d.pnm')
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '--mode', 'Gray',
                                '--batch=' + pattern, '--batch-count=2',
                                '-l', '0', '-t', '0', '-x', '20', '-y', '20')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        for index in (1, 2):
            width, height, pixels = parse_pnm(Path(pattern % index).read_bytes(), b'P5')
            self.assertEqual(pixels, oracle_gray(0, 0, width, height))
        journal = scanner_log.events(state / 'scanner.log')
        self.assertEqual(journal.count('SCAN_RESTED'), 2)
        self.assertEqual(journal.count('E1_REAPPLY'), 1)
        self.assertNotIn('UNCERTAIN', journal)

    def test_preset_resolutions_in_every_mode(self):
        # Book Pavilion presets. 100/200 dpi: the 300-dpi acquisition (same
        # traffic) resampled on the host; 600 dpi: the observed 600-dpi
        # profile (5100 x 7045 raw, lanes 0/12/24), its own traffic.
        traffic = {}
        for dpi, area in ((100, (25.4, 25.4, 50.8, 50.8)), (200, (25.4, 25.4, 50.8, 50.8)),
                          (600, (10, 20, 30, 40)), (300, (25.4, 25.4, 50.8, 50.8))):
            def at(mm):
                return int(mm * dpi / 25.4 + 0.5)
            x0, y0, x1, y1 = (at(v) for v in area)
            for mode, magic in (('Color', b'P6'), ('Gray', b'P5'), ('Lineart', b'P4')):
                with self.subTest(dpi=dpi, mode=mode):
                    name = 'dpi%d-%s' % (dpi, mode.replace(' & ', '-'))
                    env, state = self.environment(name)
                    l, t, r, b = area
                    result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm',
                                            '--resolution', str(dpi), '--mode', mode,
                                            '-l', str(l), '-t', str(t),
                                            '-x', str(r - l), '-y', str(b - t))
                    self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                    width, height, pixels = parse_pnm(result.stdout, magic)
                    self.assertEqual((width, height), (x1 - x0, y1 - y0))
                    gray = mode != 'Color'
                    if dpi == 300:
                        expected = (oracle_gray if gray else oracle_crop)(x0, y0, x1, y1)
                    elif dpi == 600:
                        expected = oracle_600(x0, y0, x1, y1, gray)
                    else:
                        expected = oracle_resampled(x0, y0, x1, y1, dpi, gray)
                    if mode == 'Lineart':
                        expected = black_white(expected, width, height)
                    self.assertEqual(pixels, expected)
                    journal = scanner_log.events(state / 'scanner.log')
                    self.assertEqual(journal[-1], 'SCAN_RESTED')
                    self.assertNotIn('UNCERTAIN', journal)
                    traffic[dpi, mode] = (state / 'traffic').read_text().split()[1:3]
        # 200 dpi: the 300-dpi traffic (observed under Windows); 100 dpi: its
        # own (DPISET 400 main scan, 850-pixel shading); 600 dpi: its own.
        for mode in ('Color', 'Gray'):
            self.assertEqual(traffic[200, mode], traffic[300, mode], mode)
            self.assertNotEqual(traffic[100, mode], traffic[300, mode], mode)
            self.assertNotEqual(traffic[600, mode], traffic[300, mode], mode)
        for dpi in (100, 200, 300, 600):
            self.assertEqual(traffic[dpi, 'Gray'], traffic[dpi, 'Lineart'], dpi)
            self.assertNotEqual(traffic[dpi, 'Gray'], traffic[dpi, 'Color'], dpi)

    def test_whole_surface_at_each_resolution(self):
        for dpi, size in ((100, (850, 1170)), (200, (1700, 2340)), (600, (5100, 7020)),
                          (300, (W, H))):
            with self.subTest(dpi=dpi):
                env, _ = self.environment('surface-%d' % dpi)
                result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm',
                                        '--resolution', str(dpi), '--mode', 'Gray')
                self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                width, height, pixels = parse_pnm(result.stdout, b'P5')
                self.assertEqual((width, height), size)
                if dpi == 600:
                    last = oracle_600(0, height - 1, width, height, True)
                elif dpi == 300:
                    last = oracle_gray(0, height - 1, width, height)
                else:
                    last = oracle_resampled(0, height - 1, width, height, dpi, True)
                self.assertEqual(pixels[-width:], last)

    def test_successive_scans_across_resolutions(self):
        # One process, as XSane: 600 dpi rests with its own session (REG80=
        # 0xFA, LPERIOD 5500); the warm E1 reapplication must accept it and
        # restore the E1 values before a 300-dpi scan, and the reverse.
        env, state = self.environment('mixed-resolutions')
        result = subprocess.run([str(self.frontend), 'resolutions'], env=env,
                                capture_output=True, text=True, timeout=900, cwd=self.tmp.name)
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        self.assertIn('XSANE_LIKE_FRONTEND_OK resolutions', result.stdout)
        journal = scanner_log.events(state / 'scanner.log')
        self.assertEqual(journal.count('SCAN_RESTED'), 5)
        self.assertEqual(journal.count('E1_APPLY'), 1)
        self.assertEqual(journal.count('E1_REAPPLY'), 4)
        self.assertNotIn('UNCERTAIN', journal)

    def test_old_lock_history_does_not_prevent_live_referencing(self):
        history = 'BEGIN_SCAN\nLOCK_POWER\nLOCK_HOMED\nABORTED_PREPOWER\n'
        env, state = self.environment('lock-stop', history=history)
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertIn('LOCK_HOMED', (state / 'scanner.log').read_text())
        self.assertEqual((state / 'scan300-trial.journal').read_text(), history)

    def test_cold_home_with_old_lock_rested_history(self):
        history = 'BEGIN_LOCK\nLOCK_POWER\nLOCK_HOMED\nLOCK_RESTED\n'
        env, state = self.environment('lock-rested-cold', history=history)
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertIn('SCAN_RESTED', (state / 'scanner.log').read_text())
        self.assertEqual((state / 'scan300-trial.journal').read_text(), history)

    def test_power_off_and_on_between_pages(self):
        # 2026-11-19 normal use: each scanimage process starts a new
        # simulated scanner, cold, carriage at the automatic-return parking
        # (a power cycle). First use (empty journal) and second page: E1 then
        # LockPosition, never a stationary probe.
        env, state = self.environment('power-cycle', history='')
        for page in (1, 2):
            result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm',
                                    '-l', '100', '-t', '150', '-x', '115.9', '-y', '147.26')
            self.assertEqual(result.returncode, 0, result.stderr[-2000:])
            width, height, pixels = parse_pnm(result.stdout)
            self.assertEqual(pixels, oracle_crop(px(100), px(150), W, H))
        journal = scanner_log.events(state / 'scanner.log')
        self.assertEqual(journal.count('E1_APPLY'), 2)
        self.assertEqual(journal.count('LOCK_HOMED'), 2)
        self.assertEqual(journal.count('SCAN_RESTED'), 2)
        self.assertNotIn('BEGIN_PROBE', journal)
        self.assertEqual(journal[-1], 'SCAN_RESTED')

    def test_power_cycle_with_the_frontend_left_open(self):
        # 2026-11-22: the scanner switched off at rest and on again while one
        # frontend keeps its handle open. The start while it is off is refused
        # before any journal record or USB request; the options are kept;
        # after each power-on the next start initializes the cold controller
        # (E1 from cold, LockPosition), as after any power cycle; without a
        # power cycle the rested session is reused.
        env, state = self.environment('frontend-power-cycle', history='')
        power = state / 'power'
        power.write_text('on 0\n')
        env['OPTICBOOK4800_SIM_POWER_FILE'] = str(power)
        result = subprocess.run([str(self.frontend), 'power-cycle'], env=env,
                                capture_output=True, text=True, timeout=900, cwd=self.tmp.name)
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        self.assertIn('XSANE_LIKE_FRONTEND_OK power-cycle', result.stdout)
        self.assertIn('scan refused before any hardware action: scanner unavailable: '
                      'Scanner 07b3:1301 not found', result.stderr)
        journal = scanner_log.events(state / 'scanner.log')
        runs = []
        for event in journal:
            if event == 'BEGIN_SCAN':
                runs.append([])
            runs[-1].append(event)
        # Four acquisitions; the refused start left no record at all.
        self.assertEqual(len(runs), 4)
        for run, preparation in zip(runs, ('E1_APPLY', 'E1_APPLY', 'E1_APPLY', 'E1_REAPPLY')):
            self.assertIn(preparation, run)
            self.assertIn('LOCK_HOMED', run)
            self.assertEqual(run[-1], 'SCAN_RESTED')
        for blocked in ('UNCERTAIN', 'ABORTED_PREPOWER', 'E1_FAILED', 'BEGIN_PROBE'):
            self.assertNotIn(blocked, journal)
        traffic = (state / 'traffic').read_text().splitlines()
        self.assertEqual(len(traffic), 4)          # no USB traffic for the refused start

    def test_old_reconciliation_does_not_require_probe(self):
        history = 'SCAN_RESTED\nBEGIN_SCAN\nUNCERTAIN\nEXTERNAL_HOME_VERIFIED\n'
        env, state = self.environment('reconciled', history=history)
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertEqual((state / 'scan300-trial.journal').read_text(), history)
        self.assertNotIn('BEGIN_PROBE', (state / 'scanner.log').read_text())

    def test_scanimage_batch_successive_scans(self):
        env, state = self.environment('batch')
        pattern = str(Path(self.tmp.name) / 'batch-%d.pnm')
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm',
                                '--batch=' + pattern, '--batch-count=3',
                                '-l', '100', '-t', '150', '-x', '115.9', '-y', '147.26')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        expected = oracle_crop(px(100), px(150), W, H)
        for index in (1, 2, 3):
            width, height, pixels = parse_pnm(Path(pattern % index).read_bytes())
            self.assertEqual((width, height), (W - px(100), H - px(150)))
            self.assertEqual(pixels, expected)
        journal = scanner_log.events(state / 'scanner.log')
        self.assertEqual(journal.count('SCAN_RESTED'), 3)
        self.assertEqual(journal.count('E1_APPLY'), 1)
        self.assertEqual(journal.count('E1_REAPPLY'), 2)
        traffic = [line.split() for line in (state / 'traffic').read_text().splitlines()]
        self.assertEqual(len(traffic), 3)
        self.assertEqual(traffic[1][1:], traffic[2][1:])   # warm sessions identical

    def test_xsane_like_session(self):
        env, state = self.environment('xsane')
        result = subprocess.run([str(self.frontend), 'normal'], env=env, capture_output=True,
                                text=True, timeout=900, cwd=self.tmp.name)
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        self.assertIn('XSANE_LIKE_FRONTEND_OK normal', result.stdout)
        journal = scanner_log.events(state / 'scanner.log')
        self.assertNotIn('UNCERTAIN', journal)
        # One cold E1, then warm reapplications only, including Color after
        # Gray / Lineart (REG04=0x2A at rest).
        self.assertEqual(journal.count('E1_APPLY'), 1)
        # Twelve normal frames, one gated mid-image cancellation and an
        # immediate cancellation that may occur before BEGIN_SCAN.
        self.assertEqual(journal.count('SCAN_RESTED'), 12)
        self.assertIn('CANCEL_RESTED', journal)
        cancellation = journal.index('CANCEL_RESTED')
        for event in ('CANCEL_REQUESTED', 'IMAGE_INTERRUPTED',
                      'CANCEL_RETURNING_HOME', 'HOME_IDLE_OBSERVED'):
            self.assertIn(event, journal[:cancellation])
        terminal = sum(journal.count(event) for event in
                       ('CANCEL_RESTED', 'LOCK_RESTED', 'ABORTED_PREPOWER'))
        self.assertIn(terminal, (1, 2))
        self.assertEqual(journal.count('BEGIN_SCAN'), 12 + terminal)
        self.assertEqual(journal[-1], 'SCAN_RESTED')
        # A cancellation before the worker starts emits no USB transcript.
        traffic = [line.split() for line in (state / 'traffic').read_text().splitlines()]
        self.assertIn(len(traffic), (13, 14))
        # Distinct selections program distinct hardware windows, while the
        # common acquisition and calibration sequence remains shared.
        self.assertGreater(len({tuple(entry[1:3]) for entry in traffic[1:11]}), 4)

    def test_calibration_faults_are_diagnosed_and_block(self):
        # Faults at the step of the first XSane hardware incident (after
        # CAL_LINE_5_SENT, before CAL_DARK_SENT) and around it. Each must end
        # in UNCERTAIN with no later command, print the already-held cause,
        # and permit a new cold synthetic device without consulting the log.
        cases = (
            ('cal-stall:1:1', 'CAL_LINE_1_SENT', 'port FAILED: data-ready: BUFEMPTY timeout'),
            ('cal-stall:1:5', 'CAL_LINE_5_SENT', 'port FAILED: data-ready: BUFEMPTY timeout'),
            ('cal-bulk-fail:1:5', 'CAL_LINE_5_SENT',
             'port FAILED: calibration bulk-IN USB count/error (actual=-7'),
            ('afe-flat-black:1:4', 'CAL_LINE_5_SENT', 'AFE feedback next input FAILED'),
            ('cal-stall:1:6', 'CAL_DARK_SENT', 'port FAILED: data-ready: BUFEMPTY timeout'),
        )
        for fault, last_command, cause in cases:
            with self.subTest(fault=fault):
                env, state = self.environment('cal-' + fault.replace(':', '-'), fault=fault)
                result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm')
                self.assertNotEqual(result.returncode, 0)
                stderr = result.stderr.decode()
                self.assertIn('Error during device I/O', stderr)
                self.assertIn('ERROR diag: phase CALIBRATE_POSITION', stderr)
                self.assertIn(cause, stderr)
                journal_path = state / 'scanner.log'
                journal = scanner_log.events(journal_path)
                self.assertEqual(journal[-3:], [last_command, 'POSITION_UNVERIFIED', 'UNCERTAIN'])
                before = journal_path.read_bytes()
                env.pop('OPTICBOOK4800_SIM_FAULT', None)
                again = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
                self.assertEqual(again.returncode, 0, again.stderr[-2000:])
                self.assertTrue(journal_path.read_bytes().startswith(before))
                self.assertEqual(scanner_log.events(journal_path)[-1], 'SCAN_RESTED')

    def test_incident_blocks_warm_session_but_not_new_cold_device(self):
        env, state = self.environment('fault', fault='lock-fail:2')
        result = subprocess.run([str(self.frontend), 'fault'], env=env, capture_output=True,
                                text=True, timeout=900, cwd=self.tmp.name)
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        self.assertIn('XSANE_LIKE_FRONTEND_OK fault', result.stdout)
        journal_path = state / 'scanner.log'
        self.assertEqual(scanner_log.events(journal_path)[-1], 'UNCERTAIN')
        before = journal_path.read_bytes()
        again = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        self.assertEqual(again.returncode, 0, again.stderr[-2000:])
        self.assertTrue(journal_path.read_bytes().startswith(before))
        self.assertEqual(scanner_log.events(journal_path)[-1], 'SCAN_RESTED')

    def test_persistent_log_records_header_and_outcome(self):
        # Every line parses; one process id per attempt; header and result are persisted.
        env, state = self.environment('log-ok')
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        rows = scanner_log.lines(state / 'scanner.log')
        scan = [text for _, _, _, component, text in rows if component == 'scan']
        self.assertEqual(scan[0], 'Request: mode Color, 300 dpi')
        self.assertTrue(scan[1].startswith('Backend revision: opticbook4800-scan '), scan[1])
        self.assertRegex(scan[-1], r'Result GOOD \(\d+\.\d{3} s\)')
        self.assertEqual(len({pid for _, pid, *_ in rows}), 1)
        self.assertEqual({level for _, _, level, _, _ in rows}, {'INFO'})

        env, state = self.environment('log-fail', fault='cal-stall:1:1')
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        self.assertNotEqual(result.returncode, 0)
        rows = scanner_log.lines(state / 'scanner.log')
        errors = [(c, text) for _, _, level, c, text in rows if level == 'ERROR']
        self.assertTrue(any(c == 'diag' and 'CALIBRATE_POSITION' in text for c, text in errors), errors)
        self.assertRegex(errors[-1][1], r'Result IO_ERROR \(\d+\.\d{3} s\): ')
        # The failure cause is on the console too, but stdout carries only image data.
        self.assertTrue(result.stdout == b'' or result.stdout.startswith(b'P6'))

    def test_environment_banner_is_logged_once_per_process(self):
        # One `env` line when the persistent log first becomes available, with
        # no personal data; a second scan in the same process adds none.
        env, state = self.environment('banner')
        result = subprocess.run(
            ['scanimage', '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20',
             '--batch=' + str(state / 'page%d.pnm'), '--batch-count=2'],
            env=env, capture_output=True, timeout=600, cwd=self.tmp.name)
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        rows = scanner_log.lines(state / 'scanner.log')
        banner = [(pid, level, text) for _, pid, level, component, text in rows
                  if component == 'env']
        self.assertEqual(len(banner), 1, banner)
        _, level, text = banner[0]
        self.assertEqual(level, 'INFO')
        match = re.fullmatch(
            r'Environment: backend (opticbook4800-scan [^;]+); build-id ([0-9a-f]{40}|unavailable); '
            r'compiler ([^;]+); libusb simulation; kernel ([^;]+); glibc (\d+\.\d+); '
            r'frontend (\S+)', text)
        self.assertIsNotNone(match, text)
        self.assertEqual(match.group(1), re.search(
            r"kScanRevision\s*=\s*\"([^\"]+)\"",
            (BACKEND / 'opticbook4800_scan_runtime.h').read_text()).group(1))
        self.assertEqual(match.group(6), 'scanimage')
        self.assertNotIn(os.environ.get('HOME', '/nonexistent-home'), text)
        self.assertNotIn(os.uname().nodename, text)
        # The banner precedes the first scan record of its process.
        components = [c for _, _, _, c, _ in rows]
        self.assertLess(components.index('env'), components.index('scan'))

    def exception_report(self, name, fault):
        env, state = self.environment(name, fault=fault)
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        rows = scanner_log.lines(state / 'scanner.log')
        reports = [text for _, _, level, c, text in rows
                   if level == 'ERROR' and 'Exception ' in text]
        return result, state, rows, reports

    def test_unexpected_exception_deep_in_the_scan_is_persisted_with_its_cause(self):
        # A software fault thrown by the (synthetic) transport at different
        # depths of one acquisition (the Kth single-register read): refused
        # fail-closed with IO_ERROR, reported once at ERROR in scanner.log and
        # on the console, with its type, catch site (basename only), and, once
        # a scan phase exists, that phase and the last session event; before
        # the result line; no stack trace and never an artificial rest state.
        logic = 'Exception std::logic_error: injected software fault; '
        plain = 'Exception int (not derived from std::exception); '
        cases = (('throw-logic', 1, logic), ('throw-logic', 60, logic),
                 ('throw-logic', 200, logic), ('throw-int', 400, plain),
                 ('throw-int', 2000, plain), ('throw-logic', 2000, logic))
        for kind, k, expected in cases:
            with self.subTest(kind=kind, read=k):
                result, state, rows, reports = self.exception_report(
                    '%s-%d' % (kind, k), '%s:1:%d' % (kind, k))
                self.assertNotEqual(result.returncode, 0)
                console = result.stderr.decode()
                self.assertEqual(len(reports), 1, reports)
                report = reports[0]
                self.assertTrue(re.search(re.escape(expected) + 'caught at ', report), report)
                self.assertRegex(report, r'caught at opticbook4800_[a-z0-9_]+\.(cpp|h):\d+ \([A-Za-z_0-9:~]+\)')
                self.assertNotIn('/', report)
                self.assertNotIn('\n', report)
                self.assertEqual(console.count('Exception '), 1, console)
                self.assertIn('opticbook4800: ERROR ', console)
                errors = [text for _, _, level, _, text in rows if level == 'ERROR']
                self.assertRegex(errors[-1], r'Result IO_ERROR \(\d+\.\d{3} s\): ')
                self.assertLess(errors.index(report), len(errors) - 1)
                events = scanner_log.events(state / 'scanner.log', strict=False)
                self.assertNotEqual(events[-1:], ['SCAN_RESTED'])
                if k >= 1000:
                    self.assertRegex(report, r'; phase [A-Z_0-9]+; session [A-Z_0-9]+$')
                    self.assertEqual(events[-1], 'UNCERTAIN')

    def test_usb_error_and_guard_refusal_are_not_reported_as_exceptions(self):
        for fault in ('read-stall:1:1', 'cal-stall:1:1', 'read-flip:1:3', 'main-short:1',
                      'main-disconnect:1', 'lock-fail:1', 'return-fail:1'):
            with self.subTest(fault=fault):
                result, state, rows, reports = self.exception_report(
                    'plain-' + fault.replace(':', '-'), fault)
                # return-fail: the image was already delivered (status GOOD).
                if fault != 'return-fail:1':
                    self.assertNotEqual(result.returncode, 0)
                self.assertEqual(reports, [])
                self.assertNotIn('Exception ', result.stderr.decode())

    def scanimage_with_level(self, name, level, fault=''):
        env, state = self.environment(name, fault=fault)
        env.pop('SANE_DEBUG_OPTICBOOK4800', None)
        if level is not None:
            env['SANE_DEBUG_OPTICBOOK4800'] = level
        result = self.scanimage(env, '-d', 'opticbook4800', '--format=pnm', '-x', '20', '-y', '20')
        return result, state

    def test_console_is_quiet_by_default_but_scanner_log_keeps_the_summary(self):
        for level in (None, '', 'not-a-number', '1', '0'):
            with self.subTest(level=level):
                result, state = self.scanimage_with_level('quiet-%s' % level, level)
                self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                self.assertEqual(result.stderr, b'', 'console not silent for a normal scan')
                scan = [t for _, _, _, c, t in scanner_log.lines(state / 'scanner.log') if c == 'scan']
                self.assertTrue(any(re.fullmatch(
                    r'Duration: preparation \d+\.\d{3} s, acquisition \d+\.\d{3} s, '
                    r'return and finalization \d+\.\d{3} s', t) for t in scan), scan)
                self.assertIn('Image acquisition complete: 176292 bytes', scan)
                self.assertRegex(scan[-1], r'Result GOOD \(\d+\.\d{3} s\)')

    def test_information_level_shows_summary_and_debug_level_the_detail(self):
        result, state = self.scanimage_with_level('info', '2')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        console = result.stderr.decode()
        for expected in ('opticbook4800: INFO scan: Backend revision: ',
                         'opticbook4800: INFO scan: Image acquisition complete: ',
                         'opticbook4800: INFO scan: Duration: preparation ',
                         'opticbook4800: INFO scan: Result GOOD ('):
            self.assertIn(expected, console)
        # Register traces and command counts are debug detail, in neither place.
        for detail in ('REG40=', 'REG0F commands', 'Final phase'):
            self.assertNotIn(detail, console)
            self.assertNotIn(detail, (state / 'scanner.log').read_text())
        self.assertIn('lock: outcome HOMED', (state / 'scanner.log').read_text())

        result, state = self.scanimage_with_level('debug', '3')
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        console = result.stderr.decode()
        self.assertIn('opticbook4800: DEBUG scan: Final phase VERIFY_HOME_IDLE; REG0F commands 10', console)
        self.assertIn('opticbook4800: DEBUG lock: forward +0 ms REG40=', console)
        self.assertIn('Final phase VERIFY_HOME_IDLE', (state / 'scanner.log').read_text())

    def test_safety_alerts_are_visible_at_every_verbosity(self):
        for level in (None, '0', '1', '2', '3'):
            with self.subTest(level=level):
                result, state = self.scanimage_with_level('alert-%s' % level, level, fault='lock-fail:1')
                self.assertNotEqual(result.returncode, 0)
                console = result.stderr.decode()
                for alert in ('opticbook4800: ERROR lock: ALERT: HOME reached but the motor is still running',
                              'opticbook4800: ERROR lock: LOCKPOSITION UNCERTAIN. Nothing more will be sent. Do NOT rerun any tool.',
                              'opticbook4800: ERROR lock: 1. Cut the scanner power now if anything still moves.',
                              'opticbook4800: ERROR session: UNCERTAIN',
                              'opticbook4800: ERROR scan: Result IO_ERROR ('):
                    self.assertIn(alert, console)
                # Below the information level the console shows nothing else.
                if level in (None, '0', '1'):
                    self.assertNotIn(' INFO ', console)
                self.assertIn('ERROR scan: Result IO_ERROR (', (state / 'scanner.log').read_text())


if __name__ == '__main__':
    unittest.main()
