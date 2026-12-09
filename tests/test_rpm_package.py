# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the embedded RPM scriptlets without touching the host or scanner."""
import fcntl
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

import test_debian_package as debian

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / 'rpm/opticbook4800-sane.spec'


def section(name):
    text = SPEC.read_text()
    match = re.search(r'^%' + name + r'\n(.*?)(?=^%[a-z]+(?:\n| ))', text,
                      re.MULTILINE | re.DOTALL)
    if not match:
        raise AssertionError(f'Missing RPM section: {name}')
    return match.group(1).rstrip() + '\n'


class RpmLifecycleTests(unittest.TestCase):
    # Reuse the exact same isolated fixture and real provisioner as the DEB tests.
    setUp = debian.DebianLifecycleTests.setUp
    fake = debian.DebianLifecycleTests.fake

    def run_script(self, name, count, ok=True):
        script = section(name).replace('/var/lib/opticbook4800', str(self.state)).replace(
            '/usr/lib/opticbook4800/provision_scanner_state.py',
            str(ROOT / 'tools/provision_scanner_state.py'))
        result = subprocess.run(['sh', '-c', script, name, str(count)], env=self.env,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode == 0, ok, result.stdout + result.stderr)
        return result

    def test_shared_scriptlet_bodies_match_debian(self):
        for name, source, arg in [('pre', 'preinst', 'install'),
                                  ('post', 'postinst', 'configure'),
                                  ('preun', 'prerm', 'remove'),
                                  ('postun', 'postrm', 'remove')]:
            expected = (ROOT / 'debian' / source).read_text().split('\n', 2)[2]
            expected = expected.replace('#DEBHELPER#\n', '').replace(
                'before dpkg can replace', 'before the package manager can replace')
            actual = section(name).split(f'set -- {arg}\n', 1)[1]
            self.assertEqual(actual.strip(), expected.strip(), name)

    def test_install_upgrade_erase_and_reinstall_preserve_state(self):
        self.run_script('pre', 1)
        self.assertFalse(self.state.exists())
        self.run_script('post', 1)
        lock = self.state / 'scanner.lock'
        log = self.state / 'logs/scanner.log'
        log.write_text('retained diagnostic')
        identity = (lock.stat().st_dev, lock.stat().st_ino)
        self.run_script('pre', 2)
        self.run_script('post', 2)
        self.run_script('preun', 1)
        self.run_script('postun', 1)
        self.run_script('preun', 0)
        self.run_script('postun', 0)
        self.run_script('pre', 1)
        self.run_script('post', 1)
        self.assertEqual((lock.stat().st_dev, lock.stat().st_ino), identity)
        self.assertEqual(log.read_text(), 'retained diagnostic')
        self.assertEqual(self.calls.read_text().splitlines().count('groupadd'), 1)
        self.assertEqual(self.calls.read_text().splitlines().count('reload'), 4)
        self.assertEqual(self.calls.read_text().splitlines().count('trigger'), 3)

    def test_busy_lock_blocks_pre_install_and_final_erase(self):
        self.run_script('post', 1)
        with (self.state / 'scanner.lock').open('r+') as held:
            fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
            for name, count in [('pre', 1), ('pre', 2), ('preun', 0), ('post', 2)]:
                self.assertIn('lock busy', self.run_script(name, count, ok=False).stderr)
            # RPM has already installed the new files by this phase of upgrade.
            # Do not turn old-version cleanup into a failing erase transaction.
            self.run_script('preun', 1)
            self.run_script('postun', 1)

    def test_legacy_service_and_state_refused(self):
        self.env['LEGACY_STATUS'] = 'enabled'
        self.assertIn('retire', self.run_script('pre', 1, ok=False).stderr)
        self.env['LEGACY_STATUS'] = 'disabled'
        self.state.mkdir()
        journal = self.state / 'scan300-trial.journal'
        journal.write_text('UNCERTAIN\n')
        self.assertIn('legacy records', self.run_script('pre', 2, ok=False).stderr)
        self.assertEqual(journal.read_text(), 'UNCERTAIN\n')
        self.assertFalse((self.state / 'scanner.lock').exists())

    def test_invalid_symlink_lock_refused(self):
        self.state.mkdir()
        (self.state / 'scanner.lock').symlink_to(self.base / 'missing')
        self.run_script('pre', 1, ok=False)
        self.run_script('preun', 0, ok=False)
        self.assertFalse((self.base / 'missing').exists())


class RpmPayloadTests(unittest.TestCase):
    def test_staged_payload_uses_target_libdir_and_never_packages_state(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            for name in ['debian/backend.conf', 'sane/udev/70-opticbook4800.rules',
                        'sane/udev/99-opticbook4800.rules',
                         'tools/provision_scanner_state.py', 'docs/upstream/sane-opticbook4800.man']:
                dst = root / name
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(ROOT / name, dst)
            (root / 'build').mkdir()
            (root / 'build/libsane-opticbook4800.so.1').write_bytes(b'fixture')
            for libdir in ('/usr/lib64', '/usr/lib'):
                stage = root / libdir.rsplit('/', 1)[1]
                script = section('install')
                for key, value in {'buildroot': str(stage), '_libdir': libdir,
                                   '_sysconfdir': '/etc', '_prefix': '/usr',
                                   '_mandir': '/usr/share/man'}.items():
                    script = script.replace('%{' + key + '}', value)
                self.assertNotIn('%{', script)
                subprocess.run(['sh', '-ec', script], cwd=root, check=True)
                self.assertEqual({str(p.relative_to(stage)) for p in stage.rglob('*') if p.is_file()}, {
                    libdir.lstrip('/') + '/sane/libsane-opticbook4800.so.1',
                    'etc/sane.d/dll.d/opticbook4800',
                    'usr/lib/udev/rules.d/70-opticbook4800.rules',
                    'usr/lib/udev/rules.d/99-opticbook4800.rules',
                    'usr/lib/opticbook4800/provision_scanner_state.py',
                    'usr/share/man/man5/sane-opticbook4800.5',
                })
                self.assertFalse((stage / 'var').exists())
