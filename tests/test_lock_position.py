# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline tests of the autonomous preparation and the gated LockPosition.

No scanner is opened: libusb is replaced by failing stubs and the device by
the synthetic GL845 model (tests/sane/gl845_scan_sim.h), whose HOME-stop
kinematics are a documented hypothesis, not firmware behaviour. Passing
these tests is NOT a physical validation of LockPosition.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from opticbook4800_sources import SOURCES  # noqa: E402
BACKEND = ROOT / 'sane/backend/opticbook4800'
RUNTIME = BACKEND / 'opticbook4800_scan_runtime.cpp'
LOCK = ROOT / 'sane/backend/opticbook4800/opticbook4800_lock_position.h'
FLAGS = ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic']
MOCK = ['-I', str(ROOT / 'tests/usb')]
SCAN = ['-DOPTICBOOK4800_ENABLE_SCAN300_USB']
FULL = ['-DOPTICBOOK4800_ENABLE_SCAN300_FULL_USB']
LOCK_GATE = ['-DOPTICBOOK4800_ENABLE_LOCK_POSITION_USB']
SUCCESSIVE = ['-DOPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB']
RECOVERY = ['-DOPTICBOOK4800_ENABLE_HOME_RECOVERY_USB']
RECOVERY_HEADER = ROOT / 'sane/backend/opticbook4800/opticbook4800_home_recovery.h'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class LockPositionTest(unittest.TestCase):
    def test_lock_source_invariants(self):
        implementation = LOCK.with_suffix('.cpp').read_text()
        source = LOCK.read_text() + implementation
        run = implementation.split('LockPositionReport LockPosition::run()')[1].split('\n}\n')[0]
        # Durable record before phase power and before each REG0F.
        order = [run.index(token) for token in (
            'record(SessionEvent::LOCK_BEGIN)', 'write_checked(gl845::REG_0x03, gl845::kLampOnControl)',
            'record(SessionEvent::LOCK_POWER)', 'write_checked(gl845::REG_0x02, 0x18)',
            'record(SessionEvent::LOCK_FWD_SENT)', 'record(SessionEvent::LOCK_REV_SENT)',
            'record(SessionEvent::LOCK_REV_HOME)', 'restore_e1();', 'record(SessionEvent::LOCK_HOMED)')]
        self.assertEqual(order, sorted(order))
        # Motion constants are static_asserts of the compiled harness; the
        # synthetic GL845 refuses any SCANRESET (REG0E) write.
        self.assertIn('Third REG0F refused', source)
        self.assertIn('outside the LockPosition allowlist', source)
        # 2026-11-20: no 5-s energized wait; the powered status checks stay.
        self.assertNotIn('observe_energized', source)
        power = run.index('write_checked(gl845::REG_0x02, 0x18);')
        self.assertLess(run.index('steady_idle(true, -1);', power),
                        run.index('record(SessionEvent::LOCK_FWD_SENT)'))

    def test_standard_lock_recovery_and_cancellation(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-lock-harness-') as tmp:
            root = Path(tmp)
            exe = root / 'harness'
            state = root / 'state'
            state.mkdir(mode=0o700)
            subprocess.run(['g++', *FLAGS, '-O1', *MOCK, *SCAN, *FULL, *LOCK_GATE,
                            *SUCCESSIVE, *RECOVERY,
                            str(ROOT / 'tests/usb/scan_lock_harness.cpp'),
                            *(str(BACKEND / name) for name in SOURCES), '-pthread',
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe), str(state)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr[-5000:])
            for marker in ('OPTICBOOK4800_LOCK_POSITION_OFFLINE_OK',
                           'OPTICBOOK4800_WINDOWS_HOME_REFERENCE_OFFLINE_OK',
                           'OPTICBOOK4800_RECOVERY_INSPECTION_OFFLINE_OK',
                           'OPTICBOOK4800_CANCEL_CLEANUP_FAULTS_OFFLINE_OK'):
                self.assertIn(marker, result.stdout)

    def test_recovery_gate_and_constants(self):
        with tempfile.TemporaryDirectory() as tmp:
            denied = subprocess.run(['g++', *FLAGS, *MOCK, *SCAN,
                                     '-DOPTICBOOK4800_ENABLE_HOME_RECOVERY_USB',
                                     '-c', str(RUNTIME), '-o', str(Path(tmp) / 'denied.o')],
                                    capture_output=True, text=True)
            self.assertNotEqual(denied.returncode, 0)
            self.assertIn('HOME recovery requires LockPosition support', denied.stderr)
        source = RECOVERY_HEADER.read_text()
        body = source.split('class HomeRecovery {')[1]
        order = [body.index(token) for token in (
            'preflight();', 'record(SessionEvent::RECOVERY_POWER)', 'write_checked(gl845::REG_0x02, 0x1c)',
            'load_tables();', 'record(SessionEvent::RECOVERY_REV_SENT)', 'move();', 'wait_home();',
            'record(SessionEvent::RECOVERY_REV_HOME)', 'restore_e1();', 'verify_restored();')]
        self.assertEqual(order, sorted(order))
        self.assertNotIn('4730', source)
        self.assertIn('Second REG0F refused', source)
        self.assertIn('outside the HOME recovery allowlist', source)
        self.assertNotIn('0x0e', body)
        self.assertNotIn('REG_0x0E', body)


if __name__ == '__main__':
    unittest.main()

