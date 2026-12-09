# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline regressions for the C++ exception report and the SANE worker boundary.

  * tests/usb/exception_report_harness.cpp: the helper in isolation (std and
    non-std exceptions, nesting, depth and size limits, control characters,
    the per-thread latch, allocation failure), strict flags and ASan/UBSan;
  * tests/sane/worker_exception_test.cpp: fake acquirers that throw from
    prepare(), acquire() (before and after the image) and release(), under
    ASan/UBSan and TSan: no std::terminate, unchanged SANE statuses, one
    release, report persisted before release.

Exceptions injected deep into the simulated scan are in test_sane_backend.py.
"""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FLAGS = ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-Wshadow', '-Wconversion',
         '-Wsign-conversion']
SANITIZERS = (('plain', []),
              ('asan', ['-O1', '-g', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=undefined']))
WORKER_SOURCES = [str(ROOT / name) for name in (
    'tests/sane/worker_exception_test.cpp',
    'sane/standalone/opticbook4800_sane_device.cpp',
    'sane/backend/opticbook4800/opticbook4800_adaptive_threshold.cpp',
    'sane/backend/opticbook4800/opticbook4800_image_modes.cpp',
    'sane/backend/opticbook4800/opticbook4800.cpp')]


def build(exe, sources, extra):
    result = subprocess.run(['g++', *FLAGS, *extra, '-I', str(ROOT / 'tests/usb'), *sources,
                             '-pthread', '-o', str(exe)], capture_output=True, text=True)
    if result.returncode != 0 and 'cannot find' in result.stderr:
        raise unittest.SkipTest('sanitizer runtime unavailable')
    if result.returncode != 0:
        raise AssertionError(result.stderr[-3000:])


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler required')
class ExceptionReportTest(unittest.TestCase):
    def test_helper_harness(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-exception-') as tmp:
            for name, extra in SANITIZERS:
                with self.subTest(build=name):
                    exe = Path(tmp) / ('report-' + name)
                    build(exe, [str(ROOT / 'tests/usb/exception_report_harness.cpp')],
                          [*extra, '-I', str(ROOT / 'sane/backend/opticbook4800')])
                    result = subprocess.run([str(exe), str(Path(tmp) / ('stderr-' + name))],
                                            capture_output=True, text=True, timeout=120)
                    self.assertEqual(result.returncode, 0, result.stderr[-3000:])
                    self.assertEqual(result.stdout, 'EXCEPTION_REPORT_OK\n')
                    self.assertNotIn('Sanitizer', result.stderr)

    def test_worker_boundary(self):
        variants = SANITIZERS + (('tsan', ['-O1', '-g', '-fsanitize=thread']),)
        with tempfile.TemporaryDirectory(prefix='opticbook-worker-') as tmp:
            for name, extra in variants:
                with self.subTest(build=name):
                    exe = Path(tmp) / ('worker-' + name)
                    build(exe, WORKER_SOURCES, extra)
                    result = subprocess.run([str(exe)], capture_output=True, text=True,
                                            timeout=120)
                    self.assertEqual(result.returncode, 0, result.stderr[-3000:])
                    self.assertEqual(result.stdout, 'WORKER_EXCEPTION_OK\n')
                    self.assertNotIn('Sanitizer', result.stderr)
                    # Every injected exception is reported at ERROR on the console.
                    self.assertIn('opticbook4800: ERROR sane: acquisition failed: Exception '
                                  'std::logic_error: scripted software fault; caught at '
                                  'opticbook4800_sane_device.cpp:', result.stderr)


if __name__ == '__main__':
    unittest.main()
