# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline tests of the native SANE sensors and bounded libusb source.

All events are synthetic; no scanner is opened.
"""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'tests'))
import scanner_log  # noqa: E402
from opticbook4800_sources import SANE_SOURCES, SOURCES  # noqa: E402
BACKEND = ROOT / 'sane/backend/opticbook4800'
BACKEND_CPP = ROOT / 'sane/standalone/opticbook4800_sane_backend.cpp'
SANE_UNITS = [str(ROOT / name) for name in SANE_SOURCES]
FLAGS = ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic']
MOCK = ['-I', str(ROOT / 'tests/usb')]
PATH_GATES = [
    '-DOPTICBOOK4800_ENABLE_SCAN300_USB',
    '-DOPTICBOOK4800_ENABLE_SCAN300_FULL_USB',
    '-DOPTICBOOK4800_ENABLE_LOCK_POSITION_USB',
    '-DOPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB']
RECOVERY = ['-DOPTICBOOK4800_ENABLE_HOME_RECOVERY_USB']
SANE_GATE = ['-DOPTICBOOK4800_ENABLE_SANE_BACKEND_USB', *RECOVERY]
from test_sane_backend import HAVE_SANE_H
HAVE_SANE = (HAVE_SANE_H and shutil.which('g++') and
             shutil.which('gcc') and shutil.which('scanimage'))


class ButtonSourceAndGateTest(unittest.TestCase):
    def test_libusb_source_reads_only_the_interrupt_endpoint(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-buttons-') as tmp:
            exe = Path(tmp) / 'buttons'
            state = Path(tmp) / 'state'
            state.mkdir(mode=0o700)
            subprocess.run(['g++', *FLAGS, *MOCK, str(ROOT / 'tests/usb/mock_libusb_buttons.cpp'),
                            str(BACKEND / 'opticbook4800_scan_journal.cpp'),
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe), str(state)], capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('OPTICBOOK4800_LIBUSB_BUTTONS_OK', result.stdout)

    def test_standard_hardware_build_includes_buttons(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-buttons-gate-') as tmp:
            out = str(Path(tmp) / 'object.o')
            built = subprocess.run(['g++', *FLAGS, '-fPIC', *MOCK, *PATH_GATES, *SANE_GATE,
                                    '-c', str(BACKEND_CPP), '-o', out],
                                   capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr)
            symbols = subprocess.check_output(['nm', '-C', out], text=True)
            self.assertIn('LibusbButtonSource::read_event', symbols)

    def test_button_source_links_only_read_only_libusb_calls(self):
        # Linked contract: the button source can call one interrupt IN and the
        # descriptor/claim/release functions, never a control or bulk transfer,
        # a halt clear, a reset or a configuration change.
        if not shutil.which('nm'):
            self.skipTest('nm required')
        with tempfile.TemporaryDirectory(prefix='opticbook-buttons-link-') as tmp:
            unit = Path(tmp) / 'buttons.cpp'
            unit.write_text('#include "sane/standalone/opticbook4800_libusb_buttons.h"\n'
                            'int main() { opticbook4800::LibusbButtonSource s("/", true);'
                            ' return static_cast<int>(s.read_event(32).kind); }\n')
            obj = str(Path(tmp) / 'buttons.o')
            subprocess.run(['g++', *FLAGS, *MOCK, '-I', str(ROOT), '-c', str(unit), '-o', obj],
                           check=True, capture_output=True)
            called = {line.split()[-1] for line in
                      subprocess.check_output(['nm', '-u', obj], text=True).splitlines()
                      if 'libusb_' in line}
        self.assertIn('libusb_interrupt_transfer', called)
        self.assertEqual(called - {'libusb_init', 'libusb_exit', 'libusb_get_device_list',
                                   'libusb_free_device_list', 'libusb_get_device_descriptor',
                                   'libusb_get_bus_number', 'libusb_get_device_address',
                                   'libusb_open', 'libusb_close', 'libusb_kernel_driver_active',
                                   'libusb_claim_interface', 'libusb_release_interface',
                                   'libusb_interrupt_transfer'}, set())
        # No hidden retry: the source and the shared matcher contain no
        # unbounded loop (the matcher's single for loop walks the device list).
        for path in ('sane/standalone/opticbook4800_libusb_buttons.h',
                     'sane/backend/opticbook4800/opticbook4800_usb_device.h'):
            code = '\n'.join(line for line in (ROOT / path).read_text().splitlines()
                             if not line.lstrip().startswith(('*', '/*', '//')))
            self.assertNotIn('while (', code, path)
            self.assertNotIn('goto', code, path)
        # The claim of a scan waits at most one second for a button poll.
        backend = BACKEND_CPP.read_text()
        self.assertIn('constexpr int kClaimWaitSeconds = 1;', backend)
        self.assertIn('std::chrono::seconds(kClaimWaitSeconds)', backend)


@unittest.skipUnless(HAVE_SANE, 'SANE headers, libsane, scanimage and compilers required')
class ButtonSaneIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='opticbook-buttons-sane-')
        root = Path(cls.tmp.name)
        cls.lib = root / 'lib'
        cls.lib.mkdir()
        subprocess.run([
            'g++', *FLAGS, '-O1', '-fPIC', '-shared', '-fvisibility=hidden', *MOCK,
            *PATH_GATES, *RECOVERY, '-DOPTICBOOK4800_SANE_BACKEND_SIMULATION', *SANE_UNITS,
            str(ROOT / 'tests/usb/libusb_failing_stubs.cpp'),
            *(str(BACKEND / name) for name in SOURCES), '-pthread', '-Wl,--no-undefined',
            '-Wl,--version-script=' + str(ROOT / 'sane/standalone/opticbook4800.exports'),
            '-Wl,-z,nodelete', '-o', str(cls.lib / 'libsane-opticbook4800.so.1')],
            check=True, capture_output=True, text=True)
        cls.poller = root / 'button_poller'
        subprocess.run(['gcc', '-std=c99', '-D_DEFAULT_SOURCE', '-Wall', '-Wextra', '-Werror',
                        str(ROOT / 'tests/sane/button_poller.c'), '-lsane', '-o',
                        str(cls.poller)], check=True, capture_output=True, text=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def environment(self, name, history='PROBE_DONE\n', presses=''):
        base = Path(self.tmp.name) / name
        conf, state = base / 'conf', base / 'state'
        conf.mkdir(parents=True)
        state.mkdir(mode=0o700)
        (conf / 'dll.conf').write_text('opticbook4800\n')
        journal = state / 'scan300-trial.journal'
        journal.write_text(history)
        journal.chmod(0o600)
        library_path = os.pathsep.join(filter(None, (str(self.lib), os.getenv('LD_LIBRARY_PATH'))))
        # The button reports are information; the console shows them only at level 2.
        env = dict(os.environ, SANE_CONFIG_DIR=str(conf), LD_LIBRARY_PATH=library_path,
                   OPTICBOOK4800_SIM_STATE_DIR=str(state),
                   OPTICBOOK4800_SIM_BUTTON_LOG=str(base / 'reads'),
                   SANE_DEBUG_OPTICBOOK4800='2')
        if presses:
            env['OPTICBOOK4800_SIM_BUTTONS'] = presses
        return env, base

    @staticmethod
    def reads(base):
        path = base / 'reads'
        return [line.split() for line in path.read_text().splitlines()] if path.exists() else []

    def test_sensors_active_without_configuration(self):
        env, base = self.environment('native', presses='1=color')
        options = subprocess.run(['scanimage', '-d', 'opticbook4800', '-A'], env=env,
                                 capture_output=True, text=True, timeout=120)
        self.assertEqual(options.returncode, 0, options.stderr)
        for name in ('button-color', 'button-gray', 'button-bw', 'button-delete'):
            self.assertIn('--%s[=(yes|no)] [no] [hardware]' % name, options.stdout)

    def test_polling_frontend_scans_per_button_and_keeps_the_resolution(self):
        # Reads 1-2: drain; 3 gray (scan); the read after the scan drains a
        # press retained during it (bw); 0x24 (two bits) is ignored; color
        # and bw scan; delete is presented but starts nothing.
        env, base = self.environment('poller',
                                     presses='3=gray,4=bw,6=0x24,8=color,12=delete,14=bw')
        result = subprocess.run([str(self.poller), '16', '250', '100'], env=env,
                                capture_output=True, text=True, timeout=600, cwd=str(base))
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        scans = [line for line in result.stdout.splitlines() if line.startswith('SCAN')]
        self.assertEqual([line.split()[1] for line in scans], ['Gray', 'Color', 'Lineart'])
        for line in scans:
            self.assertIn(' 100 850x1170 ', line)
            self.assertTrue(line.endswith('EOF'), line)
        presses = [line.split()[1] for line in result.stdout.splitlines()
                   if line.startswith('PRESS')]
        self.assertEqual(presses, ['button-gray', 'button-color', 'button-delete', 'button-bw'])
        self.assertIn('button event 0x04 pressed while not listening', result.stderr)
        self.assertIn('button event 0x24 not recognized; ignored', result.stderr)
        reads = self.reads(base)
        self.assertNotIn('HAZARD', ' '.join(' '.join(r) for r in reads))
        self.assertTrue(all(r[1] != 'HAZARD-timeout' for r in reads))
        journal = scanner_log.events(base / 'state' / 'scanner.log')
        self.assertEqual(journal.count('SCAN_RESTED'), 3)
        self.assertNotIn('UNCERTAIN', journal)

    def test_busy_and_error_reads_never_start_a_scan(self):
        # busy at read 2 -> read 3 drains the color press; error at 5 -> read
        # 6 drains gray; bw at read 8 is the only press presented.
        env, base = self.environment('busy', presses='2=busy,3=color,5=error,6=gray,8=bw')
        result = subprocess.run([str(self.poller), '10', '250', '100'], env=env,
                                capture_output=True, text=True, timeout=600, cwd=str(base))
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        scans = [line for line in result.stdout.splitlines() if line.startswith('SCAN')]
        self.assertEqual(len(scans), 1)
        self.assertIn('SCAN Lineart 100', scans[0])
        self.assertIn('button endpoint busy', result.stderr)
        self.assertIn('button endpoint read failed', result.stderr)

    def test_stale_history_does_not_block_button_scan(self):
        env, base = self.environment('blocked', history='PROBE_DONE\nBEGIN_SCAN\n',
                                     presses='2=color')
        result = subprocess.run([str(self.poller), '4', '250', '300'], env=env,
                                capture_output=True, text=True, timeout=600, cwd=str(base))
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        self.assertIn('SCAN Color 300', result.stdout)
        self.assertIn('EOF', result.stdout)
        self.assertEqual(scanner_log.events(base / 'state' / 'scanner.log')[-1], 'SCAN_RESTED')
        self.assertEqual((base / 'state' / 'scan300-trial.journal').read_text().split(), ['PROBE_DONE', 'BEGIN_SCAN'])

    def test_thread_cancellation_never_cuts_a_read(self):
        # A frontend may cancel its polling thread during a sensor query.
        # A read cut short would leave interface 0 claimed (hardware) and
        # every later scan refused; the backend defers cancellation.
        env, base = self.environment('cancel')
        env['OPTICBOOK4800_SIM_BUTTON_READ_MS'] = '120'
        exe = base / 'cancel'
        subprocess.run(['gcc', '-std=c99', '-D_DEFAULT_SOURCE', '-Wall', '-Wextra', '-Werror',
                        str(ROOT / 'tests/sane/button_cancel.c'), '-lsane', '-pthread', '-o',
                        str(exe)], check=True, capture_output=True, text=True)
        result = subprocess.run([str(exe), '30', str(base / 'reads')], env=env,
                                capture_output=True, text=True, timeout=300)
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertIn('CANCEL_DONE', result.stdout)
        during = int(result.stdout.split('CANCELLED_DURING_READ ')[1].split()[0])
        self.assertGreater(during, 0, 'no cancellation landed during a read')
        lines = [r[1] for r in self.reads(base)]
        begins = lines.count('begin')
        self.assertGreater(begins, 0)
        self.assertEqual(begins, len(lines) - begins, 'a read was cut by cancellation')

    def test_frontend_that_does_not_poll_never_reads_the_endpoint(self):
        env, base = self.environment('scanimage', presses='1=color')
        result = subprocess.run(['scanimage', '-d', 'opticbook4800', '--resolution', '100',
                                 '--format=pnm'], env=env, capture_output=True, timeout=600)
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertEqual(self.reads(base), [])

    def test_watcher_reports_presses_and_never_scans(self):
        env, base = self.environment('watch', presses='2=color,3=gray,4=bw,5=delete,6=0x10')
        exe = base / 'watch'
        subprocess.run(['gcc', '-std=c99', '-D_DEFAULT_SOURCE', '-Wall', '-Wextra', '-Werror',
                        str(ROOT / 'tests/sane/opticbook4800_button_watch.c'), '-lsane', '-o',
                        str(exe)], check=True, capture_output=True, text=True)
        result = subprocess.run([str(exe), '3', '250'], env=env, capture_output=True, text=True,
                                timeout=120)
        self.assertEqual(result.returncode, 0, result.stderr)
        presses = [line.split()[-1] for line in result.stdout.splitlines() if 'PRESS' in line]
        # Read 1 drains; 2-5 are presented once each; 0x10 is logged only.
        self.assertEqual(presses, ['button-color', 'button-gray', 'button-bw', 'button-delete'])
        for text in ('button event 0x20 (color)', 'button event 0x40 (delete)',
                     'button event 0x10 not recognized'):
            self.assertIn(text, result.stderr)
        self.assertIn('WATCH_DONE', result.stdout)
        self.assertFalse((base / 'state' / 'scanner.log').exists()) # nothing started
        source = (ROOT / 'tests/sane/opticbook4800_button_watch.c').read_text()
        source = source[source.index('*/') + 2:]           # code, not the header comment
        for forbidden in ('sane_start', 'SANE_ACTION_SET_VALUE', 'fopen', 'rename', 'unlink'):
            self.assertNotIn(forbidden, source)
