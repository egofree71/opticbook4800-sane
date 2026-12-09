# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline production journal regressions with ordinary filesystem fixtures."""
import shutil
import subprocess
import tempfile
import unittest
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler required')
class ScanJournalTest(unittest.TestCase):
    def test_rotation_exclusion_and_live_provenance(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            state = root / 'state'
            state.mkdir(mode=0o700)
            exe = root / 'rotation'
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                            str(ROOT / 'tests/usb/scan_journal_rotation.cpp'),
                            str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_journal.cpp'),
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe), str(state)], capture_output=True, text=True,
                                    timeout=30)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('JOURNAL_ROTATION_OK', result.stdout)

    def test_session_events_match_the_former_string_rules(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            state = root / 'state'
            state.mkdir(mode=0o700)
            exe = root / 'session-event'
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                            str(ROOT / 'tests/usb/session_event_harness.cpp'),
                            str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_journal.cpp'),
                            '-pthread', '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe), str(state)], capture_output=True, text=True,
                                    timeout=120)
            self.assertEqual(result.returncode, 0, result.stderr[-2000:])
            self.assertIn('SESSION_EVENT_OK events=47 pairs=2209', result.stdout)

    def test_scan_timeline_phases_and_journal_feed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            state = root / 'state'
            state.mkdir(mode=0o700)
            exe = root / 'timeline'
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                            str(ROOT / 'tests/usb/scan_timeline_harness.cpp'),
                            str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_journal.cpp'),
                            '-pthread', '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe), str(state)], capture_output=True, text=True,
                                    timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr[-2000:])
            self.assertIn('SCAN_TIMELINE_OK', result.stdout)

    @unittest.skipUnless(os.geteuid() == 0 and shutil.which('setpriv'),
                         'root required for isolated cross-UID/GID permission fixture')
    def test_production_desktop_group_and_reinstall(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            root.chmod(0o755)
            state = root / 'state'
            exe = root / 'lock-test'
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                            str(ROOT / 'tests/usb/scan_journal_rotation.cpp'),
                            str(ROOT / 'sane/backend/opticbook4800/opticbook4800_scan_journal.cpp'),
                            '-o', str(exe)], check=True, capture_output=True, text=True)
            setup = ROOT / 'tools/provision_scanner_state.py'
            home = root / 'home'
            home.mkdir(mode=0o700)
            os.chown(home, 65534, 65534)
            private_log = home / '.local/state/opticbook4800/scanner.log'
            env = dict(os.environ, HOME=str(home), XDG_STATE_HOME='relative-ignored')

            def provision(gid):
                subprocess.run([sys.executable, str(setup), str(state), str(gid),
                                '--test-prefix'], check=True, capture_output=True, text=True)

            def as_user(gid, *command, uid=65534, environ=env):
                return subprocess.run(['setpriv', '--reuid=' + str(uid), '--regid=' + str(uid),
                                       '--groups=' + str(gid), *map(str, command)], env=environ,
                                      capture_output=True, text=True, timeout=20)

            def run(gid, **kwargs):
                return as_user(gid, exe, state, 'production', **kwargs)

            provision(65533)
            lock = state / 'scanner.lock'
            inode = lock.stat().st_ino
            # Simulate an upgrade from the previous group-only packaging.
            state.chmod(0o750)
            lock.chmod(0o660)
            provision(65533)
            self.assertEqual(lock.stat().st_ino, inode)
            self.assertEqual(lock.stat().st_mode & 0o7777, 0o644)
            self.assertEqual(state.stat().st_mode & 0o7777, 0o755)
            self.assertEqual((state / 'logs').stat().st_mode & 0o7777, 0o2770)
            result = run(65532)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('LOG_AVAILABLE', result.stdout)
            self.assertIn('GROUP_TEST', private_log.read_text())
            self.assertEqual(private_log.stat().st_mode & 0o777, 0o600)
            self.assertEqual(private_log.parent.stat().st_mode & 0o777, 0o700)
            self.assertFalse((state / 'logs/scanner.log').exists())
            self.assertEqual(run(65533).returncode, 0)
            self.assertIn('GROUP_TEST', (state / 'logs/scanner.log').read_text())
            # The lock is shared even across UIDs and across access policies.
            holder = subprocess.Popen(['setpriv', '--reuid=65534', '--regid=65534',
                                       '--clear-groups', sys.executable, '-c',
                                       'import fcntl,sys; f=open(sys.argv[1]); '
                                       'fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB); print("held",flush=True); sys.stdin.read()',
                                       str(lock)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      text=True)
            try:
                self.assertEqual(holder.stdout.readline().strip(), 'held')
                blocked = run(65533, uid=65532)
                self.assertNotEqual(blocked.returncode, 0)
                self.assertIn('already locked', blocked.stderr)
            finally:
                holder.communicate(timeout=10)
            self.assertEqual(run(65533, uid=65532).returncode, 0)
            # A user who can acquire flock still cannot modify or replace the inode.
            self.assertNotEqual(as_user(65532, sys.executable, '-c',
                                        'import sys; open(sys.argv[1], "r+")', lock).returncode, 0)
            self.assertNotEqual(as_user(65533, sys.executable, '-c',
                                        'import os,sys; os.unlink(sys.argv[1])', lock).returncode, 0)
            self.assertEqual(lock.stat().st_ino, inode)
            self.assertEqual(lock.stat().st_size, 0)
            self.assertNotEqual(as_user(65532, 'cat', state / 'logs/scanner.log').returncode, 0)
            # An absolute XDG override is used, with the same bounded rotation.
            xdg = home / 'custom/state'
            xdg_env = dict(env, XDG_STATE_HOME=str(xdg))
            self.assertEqual(run(65532, environ=xdg_env).returncode, 0)
            xdg_log = xdg / 'opticbook4800/scanner.log'
            xdg_log.write_bytes(b'x' * (512 * 1024))
            self.assertEqual(run(65532, environ=xdg_env).returncode, 0)
            self.assertEqual(xdg_log.with_name('scanner.log.1').stat().st_size, 512 * 1024)
            self.assertIn('GROUP_TEST', xdg_log.read_text())
            # Insecure final directory/symlink: diagnostics fail, not exclusion.
            private_log.parent.chmod(0o755)
            result = run(65532)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('LOG_UNAVAILABLE', result.stdout)
            private_log.parent.chmod(0o700)
            private_log.unlink()
            private_log.symlink_to(lock)
            result = run(65532)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('LOG_UNAVAILABLE', result.stdout)
            self.assertEqual(lock.stat().st_size, 0)
            # Group migration keeps the exact inode and preserves earlier logs.
            provision(65532)
            self.assertEqual(lock.stat().st_ino, inode)
            self.assertEqual(run(65532).returncode, 0)
            archive, = list(state.glob('legacy-*'))
            self.assertIn('GROUP_TEST', (archive / 'logs/scanner.log').read_text())
            self.assertEqual(archive.stat().st_mode & 0o777, 0o700)
            self.assertNotEqual(as_user(65532, 'cat', archive / 'logs/scanner.log').returncode, 0)
            # Fail closed if a mandatory production resource is insecure/missing.
            lock.chmod(0o666)
            self.assertNotEqual(run(65532).returncode, 0)
            lock.chmod(0o644)
            state.chmod(0o775)
            self.assertNotEqual(run(65532).returncode, 0)
            state.chmod(0o755)
            lock.unlink()
            self.assertNotEqual(run(65532).returncode, 0)
            self.assertFalse(lock.exists())
