# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline ELF loader checks for the real SANE entry points over a synthetic GL845.

The standard Linux build deliberately retains process-local admission state
across sane_exit/dlclose. An additional unpinned test link verifies the C++
cleanup ordering at actual unload; neither DSO has access to real USB.
"""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from test_sane_backend import (BACKEND, FLAGS, HAVE_SANE_H, MOCK, PATH_GATES, ROOT,
                               SANE_UNITS, SIMULATION, SOURCES, STANDALONE)

EXPORTS = {
    'sane_opticbook4800_' + suffix for suffix in (
        'init', 'exit', 'get_devices', 'open', 'close', 'get_option_descriptor',
        'control_option', 'get_parameters', 'start', 'read', 'cancel',
        'set_io_mode', 'get_select_fd')
}


@unittest.skipUnless(sys.platform.startswith('linux') and HAVE_SANE_H and
                     shutil.which('nm'), 'Linux ELF, C++ compiler, SANE headers and nm required')
class DsoLifecycleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='opticbook-dso-')
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.root = Path(cls.tmp.name)
        # Compile once, link twice: the unpinned DSO is a test fixture only.
        objects = []
        units = [*SANE_UNITS, str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
                 *(str(BACKEND / name) for name in SOURCES)]
        for i, unit in enumerate(units):
            obj = cls.root / f'unit-{i}.o'
            subprocess.run(['g++', *FLAGS, '-O1', '-fPIC', '-fvisibility=hidden',
                            *MOCK, *PATH_GATES, *SIMULATION, '-pthread',
                            '-c', unit, '-o', str(obj)], check=True, capture_output=True)
            objects.append(str(obj))
        cls.libraries = {}
        for mode in ('standard', 'unpinned'):
            path = cls.root / (mode + '.so')
            link = ['-Wl,-z,nodelete'] if mode == 'standard' else []
            subprocess.run(['g++', '-shared', *objects, '-pthread', '-Wl,--no-undefined',
                            '-Wl,--version-script=' + str(STANDALONE / 'opticbook4800.exports'),
                            *link, '-o', str(path)], check=True, capture_output=True)
            cls.libraries[mode] = path
        cls.harness = cls.root / 'lifecycle'
        subprocess.run(['g++', *FLAGS, str(ROOT / 'tests/sane/dso_lifecycle.cpp'),
                        '-pthread', '-ldl', '-o', str(cls.harness)],
                       check=True, capture_output=True)

    def test_exact_sane_exports(self):
        for path in self.libraries.values():
            symbols = subprocess.check_output(['nm', '-D', '--defined-only', str(path)], text=True)
            self.assertEqual({line.split()[-1] for line in symbols.splitlines()}, EXPORTS)
        # Keep the test link and actual standalone build policy synchronized.
        script = (ROOT / 'tools/build_sane_backend.sh').read_text()
        self.assertIn('-Wl,-z,nodelete', script)
        self.assertIn('-Wl,--version-script=sane/standalone/opticbook4800.exports', script)

    def run_fixture(self, mode, scenario):
        state = self.root / (mode + '-' + scenario)
        state.mkdir(mode=0o700)
        # Do not inherit externally selected fault, power or fixture options.
        env = {key: value for key, value in os.environ.items()
               if not key.startswith('OPTICBOOK4800_SIM_')}
        result = subprocess.run([str(self.harness), str(self.libraries[mode]), str(state), scenario],
                                capture_output=True, text=True, env=env, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return (state / 'scanner.log').read_text()

    def test_close_exit_and_reload(self):
        log = self.run_fixture('standard', 'cycles')
        self.assertEqual(log.count('session: CANCEL_RESTED\n'), 3)
        self.assertNotIn('session: UNCERTAIN\n', log)

    def test_incident_survives_logical_reload(self):
        log = self.run_fixture('standard', 'incident-reload')
        self.assertEqual(log.count('session: MAIN_SCAN_SENT\n'), 1)
        self.assertIn('session: UNCERTAIN\n', log)

    def test_process_exit_with_active_worker(self):
        log = self.run_fixture('standard', 'process-exit')
        self.assertIn('session: CANCEL_RESTED\n', log)
        self.assertNotIn('session: UNCERTAIN\n', log)

    def test_actual_unload_in_test_variant(self):
        log = self.run_fixture('unpinned', 'unpinned-cycles')
        self.assertEqual(log.count('session: CANCEL_RESTED\n'), 3)
        log = self.run_fixture('unpinned', 'implicit-unload')
        self.assertIn('session: CANCEL_RESTED\n', log)
        self.assertNotIn('session: UNCERTAIN\n', log)
