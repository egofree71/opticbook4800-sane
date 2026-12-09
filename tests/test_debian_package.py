# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline packaging lifecycle tests: isolated files and mocked system services."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DebianLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name)
        self.state = self.base / 'var/lib/opticbook4800'
        self.state.parent.mkdir(parents=True)
        self.bin = self.base / 'bin'
        self.bin.mkdir()
        self.calls = self.base / 'calls'
        self.calls.touch()
        self.env = dict(os.environ, PATH=f'{self.bin}:{os.environ["PATH"]}',
                        CALLS=str(self.calls), FIXTURE_GROUP=str(os.getgid()),
                        GROUP_FILE=str(self.base / 'group'), LEGACY_STATUS='disabled',
                        LEGACY_ACTIVE='0')
        self.fake('systemctl', '''case "$1" in
is-enabled) echo "$LEGACY_STATUS" ;;
is-active) [ "$LEGACY_ACTIVE" = 1 ] ;;
*) exit 99 ;;
esac''')
        self.fake('getent', '''[ "$*" = 'group opticbook4800' ] || exit 99
[ -f "$GROUP_FILE" ] || exit 2
printf 'opticbook4800:x:%s:\\n' "$FIXTURE_GROUP"''')
        self.fake('groupadd', '''[ "$*" = '--system opticbook4800' ] || exit 99
touch "$GROUP_FILE"
echo groupadd >> "$CALLS"''')
        self.fake('udevadm', '''case "$*" in
'control --reload-rules') echo reload >> "$CALLS"; [ "${RELOAD_FAIL:-0}" = 0 ] ;;
'trigger --action=change --subsystem-match=usb --attr-match=idVendor=07b3 --attr-match=idProduct=1301 --settle')
    echo trigger >> "$CALLS"; [ "${TRIGGER_FAIL:-0}" = 0 ] ;;
*) exit 99 ;;
esac''')
        # No fake Python logic: execute the actual provisioner with its existing
        # isolated-fixture mode, without changing the host's user/group database.
        self.fake('python3', f'exec "{shutil.which("python3")}" "$@" --test-prefix')

    def fake(self, name, body):
        path = self.bin / name
        path.write_text('#!/bin/sh\nset -e\n' + body + '\n')
        path.chmod(0o755)

    def run_script(self, name, arg, ok=True):
        # Only the test copy is relocated; production maintainer scripts use
        # fixed system paths and do not accept arbitrary environment prefixes.
        text = (ROOT / 'debian' / name).read_text().replace(
            '/var/lib/opticbook4800', str(self.state)).replace(
            '/usr/lib/opticbook4800/provision_scanner_state.py',
            str(ROOT / 'tools/provision_scanner_state.py'))
        result = subprocess.run(['sh', '-c', text, name, arg], env=self.env,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode == 0, ok, result.stdout + result.stderr)
        return result

    def test_install_upgrade_remove_and_reinstall_keep_lock_and_logs(self):
        self.run_script('preinst', 'install')
        self.assertFalse(self.state.exists())
        self.run_script('postinst', 'configure')
        lock = self.state / 'scanner.lock'
        log = self.state / 'logs/scanner.log'
        log.write_text('existing diagnostic')
        inode = lock.stat().st_ino
        self.run_script('prerm', 'upgrade')
        self.run_script('preinst', 'upgrade')
        self.run_script('postinst', 'configure')
        self.run_script('prerm', 'remove')
        self.run_script('postrm', 'remove')
        self.run_script('postrm', 'purge')
        self.run_script('preinst', 'install')
        self.run_script('postinst', 'configure')
        self.assertEqual(lock.stat().st_ino, inode)
        self.assertEqual(log.read_text(), 'existing diagnostic')
        self.assertEqual(self.calls.read_text().splitlines().count('groupadd'), 1)
        self.assertEqual(self.calls.read_text().splitlines().count('reload'), 5)
        self.assertEqual(self.calls.read_text().splitlines().count('trigger'), 3)

    def test_refresh_failure_is_nonfatal_and_reload_failure_skips_trigger(self):
        self.env['RELOAD_FAIL'] = '1'
        result = self.run_script('postinst', 'configure')
        self.assertIn('could not refresh USB permissions', result.stderr)
        self.assertNotIn('trigger', self.calls.read_text().splitlines())
        self.env.update(RELOAD_FAIL='0', TRIGGER_FAIL='1')
        result = self.run_script('postinst', 'configure')
        self.assertIn('could not refresh USB permissions', result.stderr)
        self.assertIn('trigger', self.calls.read_text().splitlines())
        self.assertNotIn('usermod', result.stdout + result.stderr)

    def test_busy_lock_refuses_upgrade_and_removal(self):
        self.run_script('postinst', 'configure')
        lock = self.state / 'scanner.lock'
        with lock.open('r+') as held:
            fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
            for script, arg in [('preinst', 'upgrade'), ('prerm', 'remove'),
                                ('prerm', 'upgrade'), ('postinst', 'configure')]:
                with self.subTest(script=script, arg=arg):
                    result = self.run_script(script, arg, ok=False)
                    self.assertIn('lock busy', result.stderr)

    def test_active_or_enabled_legacy_service_refuses_install(self):
        for status, active in [('enabled', '0'), ('enabled-runtime', '0'),
                               ('disabled', '1')]:
            self.env.update(LEGACY_STATUS=status, LEGACY_ACTIVE=active)
            self.assertIn('retire', self.run_script('preinst', 'install', ok=False).stderr)
        self.assertFalse(self.state.exists())

    def test_symlink_lock_is_refused(self):
        self.state.mkdir()
        (self.state / 'scanner.lock').symlink_to(self.base / 'nonexistent')
        self.run_script('preinst', 'install', ok=False)
        self.run_script('prerm', 'remove', ok=False)
        self.assertFalse((self.base / 'nonexistent').exists())

    def test_legacy_state_is_not_migrated(self):
        self.state.mkdir(mode=0o700)
        legacy = self.state / 'scan300-trial.journal'
        legacy.write_text('UNCERTAIN\n')
        self.assertIn('legacy records detected',
                      self.run_script('preinst', 'install', ok=False).stderr)
        result = self.run_script('postinst', 'configure', ok=False)
        self.assertIn('Legacy files detected', result.stderr)
        self.assertEqual(legacy.read_text(), 'UNCERTAIN\n')
        self.assertFalse((self.state / 'scanner.lock').exists())


class PackageBuildTests(unittest.TestCase):
    def test_explicit_hardware_package_build_uses_production_flags(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            tools = base / 'tools'
            tools.mkdir()
            for name in ['build_sane_backend.sh', 'opticbook4800_sources.py']:
                shutil.copyfile(ROOT / 'tools' / name, tools / name)
            pkg = base / 'pkg-config'
            pkg.write_text('#!/bin/sh\n[ "$1" != --libs ] || echo -lusb-1.0\n')
            pkg.chmod(0o755)
            compiler = base / 'compiler'
            compiler.write_text('#!/usr/bin/env python3\nimport json, os, sys\n'
                                'if "-shared" in sys.argv:\n'
                                '    with open(os.environ["ARGS"], "w") as f:\n'
                                '        json.dump(sys.argv[1:], f)\n')
            compiler.chmod(0o755)
            args = base / 'args.json'
            result = subprocess.run(['bash', str(tools / 'build_sane_backend.sh'),
                                     '--hardware-package'], stdin=subprocess.DEVNULL,
                                    env=dict(os.environ, CXX=str(compiler), ARGS=str(args),
                                             PATH=f'{base}:{os.environ["PATH"]}',
                                             CPPFLAGS='-D_FORTIFY_SOURCE=3',
                                             CXXFLAGS='-O3 -flto -fstack-protector-strong',
                                             LDFLAGS='-Wl,-z,relro -Wl,-z,now'),
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            flags = json.loads(args.read_text())
            for flag in ['-DOPTICBOOK4800_ENABLE_SANE_BACKEND_USB', '-O1',
                         '-Wl,-z,nodelete', '-lusb-1.0', '-D_FORTIFY_SOURCE=3',
                         '-fstack-protector-strong', '-Wl,-z,relro', '-Wl,-z,now', '-fno-lto',
                         '-Wl,--version-script=sane/standalone/opticbook4800.exports']:
                self.assertIn(flag, flags)
            self.assertLess(flags.index('-O3'), flags.index('-O1'))
            self.assertLess(flags.index('-flto'), flags.index('-fno-lto'))
            self.assertNotIn('-DOPTICBOOK4800_SANE_BACKEND_SIMULATION', flags)
            self.assertNotIn('tests/usb/libusb_failing_stubs.cpp', flags)
            self.assertEqual(flags[-2:], ['-o', 'build/libsane-opticbook4800.so.1'])

    def test_legacy_rule_migration_version_boundary(self):
        if not shutil.which('dpkg'):
            self.skipTest('dpkg required')
        lines = (ROOT / 'debian/opticbook4800-sane.maintscript').read_text().splitlines()
        self.assertEqual({line.split()[1] for line in lines}, {
            '/etc/udev/rules.d/70-opticbook4800.rules',
            '/etc/udev/rules.d/99-opticbook4800.rules',
        })
        current = (ROOT / 'debian/changelog').read_text().split('(', 1)[1].split(')', 1)[0]
        for line in lines:
            command, path, threshold = line.split()
            self.assertEqual(command, 'rm_conffile')
            for old in ('0.1.0~pre1-1', '0.1.0~pre1-2', '0.1.0~pre1-2~deb13'):
                subprocess.run(['dpkg', '--compare-versions', old, 'lt', threshold], check=True)
            subprocess.run(['dpkg', '--compare-versions', current, 'gt', threshold], check=True)

    def test_rule_migration_preserves_modified_conffile(self):
        if not shutil.which('dpkg-maintscript-helper') or not shutil.which('dpkg-query'):
            self.skipTest('dpkg migration helper required')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            db = root / 'var/lib/dpkg'
            (db / 'info').mkdir(parents=True)
            package = 'opticbook4800-sane'
            lines = (ROOT / 'debian/opticbook4800-sane.maintscript').read_text().splitlines()
            conffiles = []
            paths = []
            for line in lines:
                _, path, _ = line.split()
                paths.append(path)
                original = (ROOT / 'sane/udev' / Path(path).name).read_bytes()
                local = root / path.lstrip('/')
                local.parent.mkdir(parents=True, exist_ok=True)
                local.write_bytes(original)
                conffiles.append(f' {path} {hashlib.md5(original).hexdigest()}')
            modified = root / paths[1].lstrip('/')
            custom = modified.read_bytes() + b'\n# local administrator comment\n'
            modified.write_bytes(custom)
            (db / 'status').write_text(
                f'Package: {package}\nStatus: install ok installed\nPriority: optional\n'
                'Section: graphics\nArchitecture: amd64\nVersion: 0.1.0~pre1-2\n'
                'Maintainer: Test <test@example.invalid>\nDescription: isolated fixture\n'
                'Conffiles:\n' + '\n'.join(conffiles) + '\n\n')
            (db / 'info' / f'{package}.list').write_text('\n'.join(paths) + '\n')
            env = dict(os.environ, DPKG_ROOT=str(root), DPKG_ADMINDIR=str(db),
                       DPKG_MAINTSCRIPT_PACKAGE=package, DPKG_MAINTSCRIPT_ARCH='amd64')
            for phase, action in [('preinst', 'upgrade'), ('postinst', 'configure')]:
                for line in lines:
                    subprocess.run(['dpkg-maintscript-helper', *line.split(), package,
                                    '--', action, '0.1.0~pre1-2'],
                                   env=dict(env, DPKG_MAINTSCRIPT_NAME=phase),
                                   check=True, capture_output=True, text=True)
            for path in paths:
                self.assertFalse((root / path.lstrip('/')).exists())
            self.assertFalse(Path(str(root / paths[0].lstrip('/')) + '.dpkg-bak').exists())
            self.assertEqual(Path(str(modified) + '.dpkg-bak').read_bytes(), custom)

    def test_payload_contains_only_runtime_files_and_no_lock(self):
        if not shutil.which('dpkg-architecture') or not shutil.which('make'):
            self.skipTest('Debian architecture tools required')
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            for rel in ['debian/rules', 'debian/backend.conf',
                        'sane/udev/70-opticbook4800.rules',
                        'sane/udev/99-opticbook4800.rules',
                        'tools/provision_scanner_state.py',
                        'docs/upstream/sane-opticbook4800.man']:
                dest = base / rel
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(ROOT / rel, dest)
            (base / 'build').mkdir()
            (base / 'build/libsane-opticbook4800.so.1').write_bytes(b'fixture only')
            subprocess.run(['make', '-f', 'debian/rules', 'override_dh_auto_install'],
                           cwd=base, check=True, capture_output=True)
            stage = base / 'debian/opticbook4800-sane'
            arch = subprocess.check_output(['dpkg-architecture', '-qDEB_HOST_MULTIARCH'],
                                           text=True).strip()
            self.assertEqual({str(p.relative_to(stage)) for p in stage.rglob('*') if p.is_file()}, {
                f'usr/lib/{arch}/sane/libsane-opticbook4800.so.1',
                'etc/sane.d/dll.d/opticbook4800',
                'usr/lib/udev/rules.d/70-opticbook4800.rules',
                'usr/lib/udev/rules.d/99-opticbook4800.rules',
                'usr/lib/opticbook4800/provision_scanner_state.py',
                'usr/share/man/man5/sane-opticbook4800.5',
            })
            self.assertFalse((stage / 'var').exists())
            self.assertEqual((stage / 'etc/sane.d/dll.d/opticbook4800').read_text(),
                             '# OpticBook 4800 backend (tools/install_opticbook4800.sh)\nopticbook4800\n')
