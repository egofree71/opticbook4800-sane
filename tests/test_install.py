# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline installation and selective retirement of the legacy project service.

A temporary prefix and simulated system tools prevent host changes.
"""
from pathlib import Path
import os
import fcntl
import shutil
import stat
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
INSTALLER = ROOT / 'tools/install_opticbook4800.sh'
UNIT = 'opticbook4800-buttons.service'
ROOT_RUN = os.geteuid() == 0

FAKE_SYSTEMCTL = r'''#!/bin/bash
# Fake systemctl: records calls; unit states are files of $FAKE_STATE.
echo "systemctl $*" >> "$FAKE_STATE/calls"
cmd=$1; shift
[[ "${1:-}" == --quiet ]] && shift
now=0; [[ "${1:-}" == --now ]] && { now=1; shift; }
f="$FAKE_STATE/${1:-none}"
case "$cmd" in
  daemon-reload) exit 0 ;;
  is-enabled) s=$(cat "$f.enabled" 2>/dev/null || echo not-found); echo "$s"; [[ $s == enabled ]] ;;
  is-active) [[ -e "$f.active" ]] ;;
  enable) [[ "$(cat "$f.enabled" 2>/dev/null)" == masked ]] && exit 1
          echo enabled > "$f.enabled"; (( now )) && touch "$f.active"; exit 0 ;;
  disable) [[ -e "$FAKE_STATE/fail-stop" ]] && exit 1
           [[ "$(cat "$f.enabled" 2>/dev/null)" == masked ]] || echo disabled > "$f.enabled"
           (( now )) && rm -f "$f.active"; exit 0 ;;
  start|restart) [[ "$(cat "$f.enabled" 2>/dev/null)" == masked ]] && exit 1; touch "$f.active" ;;
  stop) rm -f "$f.active" ;;
  unmask|mask) exit 1 ;;
  *) exit 1 ;;
esac
'''
FAKE_DPKG_QUERY = r'''#!/bin/bash
grep -qx "${@: -1}" "$FAKE_STATE/packages" && echo "install ok installed"
'''
FAKE_RPM = r'''#!/bin/bash
[[ "$*" == '-q --quiet opticbook4800-sane' ]] && [[ -e "$FAKE_STATE/rpm-installed" ]]
'''
FAKE_APT = r'''#!/bin/bash
# Fake package manager; no host changes.
echo "apt-get $*" >> "$FAKE_STATE/calls"
shift 2
for package in "$@"; do
  echo "$package" >> "$FAKE_STATE/packages"
done
'''


class InstallerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='opticbook-install-')
        base = Path(self.tmp.name)
        os.chmod(base, 0o755)
        self.root = base / 'root'
        self.state = base / 'state'
        self.fakes = base / 'fakes'
        for directory in (self.root, self.state, self.fakes):
            directory.mkdir()
        self.libdir = self.root / 'usr/lib/x86_64-linux-gnu/sane'
        self.libdir.mkdir(parents=True)
        (self.libdir / 'libsane-net.so.1').write_bytes(b'other backend')
        self.library = base / 'libsane-opticbook4800.so.1'
        self.library.write_bytes(b'backend v1')
        for name, text in (('systemctl', FAKE_SYSTEMCTL), ('dpkg-query', FAKE_DPKG_QUERY),
                           ('apt-get', FAKE_APT), ('rpm', FAKE_RPM)):
            (self.fakes / name).write_text(text)
            (self.fakes / name).chmod(0o755)
        (self.state / 'packages').write_text('util-linux\nsane-utils\npython3\n')
        (self.state / 'calls').write_text('')
        self.pages = base / 'pages'
        self.env = dict(os.environ, FAKE_STATE=str(self.state),
                        OPTICBOOK4800_INSTALL_ROOT=str(self.root), OPTICBOOK4800_SUDO='',
                        OPTICBOOK4800_SYSTEMCTL=str(self.fakes / 'systemctl'),
                        OPTICBOOK4800_APT_GET=str(self.fakes / 'apt-get'),
                        OPTICBOOK4800_DPKG_QUERY=str(self.fakes / 'dpkg-query'),
                        OPTICBOOK4800_RPM=str(self.fakes / 'rpm'))

    def tearDown(self):
        self.tmp.cleanup()

    @property
    def settings(self):
        return self.root / 'etc/opticbook4800/button-scan.conf'

    @property
    def unit(self):
        return self.root / 'usr/local/lib/systemd/system' / UNIT

    def install(self, *arguments, expect=0):
        result = subprocess.run(['bash', str(INSTALLER), *arguments], env=self.env,
                                capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, expect, result.stdout + result.stderr)
        return result

    def install_default(self, *extra, expect=0):
        return self.install('install', '--library', str(self.library), *extra, expect=expect)

    def calls(self):
        return (self.state / 'calls').read_text().splitlines()

    def set_unit(self, unit, state, active=False):
        (self.state / (unit + '.enabled')).write_text(state + '\n')
        if active:
            (self.state / (unit + '.active')).touch()

    def assert_mode(self, path, mode):
        status = path.lstat()
        self.assertEqual(stat.S_IMODE(status.st_mode), mode, path)
        self.assertEqual(status.st_uid, 0 if ROOT_RUN else os.getuid(), path)

    def test_fresh_install(self):
        (self.state / 'packages').write_text('')
        self.install_default()
        installed = self.libdir / 'libsane-opticbook4800.so.1'
        self.assertEqual(installed.read_bytes(), b'backend v1')
        self.assert_mode(installed, 0o644)
        entry = self.root / 'etc/sane.d/dll.d/opticbook4800'
        self.assertEqual(entry.read_text().splitlines()[-1], 'opticbook4800')
        self.assertFalse((self.root / 'etc/sane.d/dll.conf').exists())
        scanner = self.root / 'var/lib/opticbook4800'
        self.assert_mode(scanner, 0o755)
        self.assert_mode(scanner / 'scanner.lock', 0o644)
        self.assert_mode(scanner / 'logs', 0o2770)
        self.assertFalse((scanner / 'motion-trial.journal').exists())
        rule = self.root / 'etc/udev/rules.d/99-opticbook4800.rules'
        self.assert_mode(rule, 0o644)
        self.assertIn('GROUP:="opticbook4800", MODE:="0660"', rule.read_text())
        early = rule.with_name('70-opticbook4800.rules')
        self.assert_mode(early, 0o644)
        self.assertIn('ATTR{idVendor}=="07b3", ATTR{idProduct}=="1301", TAG+="uaccess"', early.read_text())
        self.assertFalse(list(self.root.rglob('.*.new')))
        self.assertFalse(self.pages.exists())
        self.assertFalse(self.unit.exists())
        self.assertFalse(self.settings.exists())
        self.assertFalse((self.root / 'etc/opticbook4800').exists())
        self.assertEqual([c for c in self.calls() if c.startswith('apt-get')],
                         ['apt-get install -y python3 sane-utils'])
        self.assertFalse([c for c in self.calls() if 'systemctl disable' in c or
                          'systemctl start' in c or 'systemctl enable' in c])

    def test_source_install_requests_build_dependencies(self):
        # Exercise the default installer path without a compiler or hardware.
        # A temporary source tree replaces only the compilation script.
        repo = self.root.parent / 'source'
        tools = repo / 'tools'
        tools.mkdir(parents=True)
        for name in ('install_opticbook4800.sh', 'provision_scanner_state.py'):
            shutil.copy2(ROOT / 'tools' / name, tools / name)
        shutil.copytree(ROOT / 'sane' / 'udev', repo / 'sane' / 'udev')
        build = tools / 'build_sane_backend.sh'
        build.write_text("""#!/bin/bash
set -eu
[[ "$1" == --hardware ]]
for package in g++ pkg-config libusb-1.0-0-dev libsane-dev; do
    grep -qx "$package" "$FAKE_STATE/packages"
done
cd "$(dirname "$0")/.."
mkdir -p build
printf 'compiled backend' > build/libsane-opticbook4800.so.1
""")
        build.chmod(0o755)
        result = subprocess.run(['bash', str(tools / INSTALLER.name)],
                                env=self.env, capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual([c for c in self.calls() if c.startswith('apt-get')],
                         ['apt-get install -y g++ pkg-config libusb-1.0-0-dev libsane-dev'])
        self.assertEqual((self.libdir / 'libsane-opticbook4800.so.1').read_bytes(),
                         b'compiled backend')

    def create_old_installation(self, state='enabled', active=True):
        paths = [
            self.unit, self.settings,
            self.root / 'usr/local/lib/opticbook4800/opticbook4800-button-scan',
            self.root / 'usr/local/lib/opticbook4800/opticbook4800-button-log',
            self.root / 'etc/opticbook4800/scanbd/scanbd.conf',
            self.root / 'etc/opticbook4800/scanbd/opticbook4800.conf',
            self.root / 'etc/opticbook4800/scanbd/sane.d/dll.conf',
            self.root / 'etc/opticbook4800/scanbd/sane.d/opticbook4800.conf',
        ]
        for path in paths:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('old project component')
        self.set_unit(UNIT, state, active)
        return paths

    def test_reinstall_preserves_data_and_unrelated_configuration(self):
        self.install_default()
        scanner = self.root / 'var/lib/opticbook4800'
        inode = (scanner / 'scanner.lock').stat().st_ino
        paths = self.create_old_installation(state='disabled', active=False)
        preserved = [
            self.pages / 'page-0001.png', self.pages / 'deleted/page-0002.png',
            self.root / 'var/lib/opticbook4800-button-scan/scan.interrupted',
            self.root / 'var/lib/opticbook4800-button-scan/last-page',
            scanner / 'logs/scanner.log',
            self.root / 'etc/scanbd/scanner.d/other-scanner.conf',
            self.root / 'etc/scanbd/dll.conf', self.root / 'etc/sane.d/dll.conf',
            self.root / 'etc/opticbook4800/scanbd/custom-file',
        ]
        for path in preserved:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'preserve')
        self.set_unit('scanbd.service', 'enabled', active=True)
        self.set_unit('scanbm.socket', 'enabled', active=True)
        (self.state / 'packages').write_text('sane-utils\npython3\nscanbd\n')
        (self.state / 'calls').write_text('')
        self.library.write_bytes(b'backend v2')
        self.install_default()
        self.assertEqual((self.libdir / 'libsane-opticbook4800.so.1').read_bytes(), b'backend v2')
        for path in paths:
            self.assertEqual(path.read_bytes(), b'old project component', path)
        for path in preserved:
            self.assertEqual(path.read_bytes(), b'preserve', path)
        self.assertEqual((scanner / 'scanner.lock').stat().st_ino, inode)
        calls = self.calls()
        self.assertFalse([c for c in calls if c.startswith(('systemctl disable', 'systemctl daemon-reload'))])
        self.assertFalse([c for c in calls if ('scanbd.service' in c or 'scanbm.socket' in c)
                          and not c.startswith('systemctl is-')])
        self.assertFalse([c for c in calls if c.startswith('apt-get')])
        self.assertTrue((self.state / 'scanbd.service.active').exists())
        self.assertTrue((self.state / 'scanbm.socket.active').exists())
        (self.state / 'calls').write_text('')
        self.install_default()
        self.assertFalse([c for c in self.calls() if 'disable' in c or 'start' in c])

    def test_active_legacy_service_refuses_update_without_changes(self):
        self.install_default()
        paths = self.create_old_installation()
        self.library.write_bytes(b'backend v2')
        result = self.install_default(expect=1)
        self.assertIn('Retire ' + UNIT, result.stderr)
        self.assertTrue(all(path.exists() for path in paths))
        self.assertEqual((self.libdir / 'libsane-opticbook4800.so.1').read_bytes(), b'backend v1')

    def test_masked_service_stays_masked(self):
        paths = self.create_old_installation(state='masked', active=False)
        self.install_default()
        self.assertTrue(all(path.exists() for path in paths))
        self.assertEqual((self.state / (UNIT + '.enabled')).read_text().strip(), 'masked')
        self.assertFalse([c for c in self.calls() if 'unmask' in c or 'disable' in c])

    def test_partial_old_installation_without_service(self):
        paths = self.create_old_installation(state='disabled', active=False)
        self.unit.unlink()
        trial = self.root / 'etc/scanbd/opticbook4800.conf'
        trial.parent.mkdir(parents=True)
        trial.write_text('manually configured')
        result = self.install_default()
        self.assertTrue(all(path.exists() for path in paths if path != self.unit))
        self.assertEqual(trial.read_text(), 'manually configured')
        self.assertIn('manual-trial entries', result.stdout)
        self.assertFalse([c for c in self.calls() if 'disable' in c or 'start' in c])

    def test_legacy_records_refused_without_mutation(self):
        state = self.root / 'var/lib/opticbook4800'
        state.mkdir(parents=True, mode=0o700)
        old = state / 'motion-trial.journal'
        old.write_text('RESTORED\n')
        old.chmod(0o600)
        journal = state / 'scan300-trial.journal'
        journal.write_text('BEGIN_SCAN\nUNCERTAIN\n')
        journal.chmod(0o600)
        inode = old.stat().st_ino
        result = self.install_default(expect=1)
        self.assertIn('Legacy files detected', result.stderr)
        self.assertFalse((state / 'scanner.lock').exists())
        self.assertEqual(old.stat().st_ino, inode)
        self.assertEqual(old.read_text(), 'RESTORED\n')
        self.assertEqual(journal.read_text(), 'BEGIN_SCAN\nUNCERTAIN\n')
        self.assertFalse(list(state.glob('legacy-*')))
        self.install_default('--migrate-legacy', expect=2)

    def test_existing_migrated_install_and_busy_lock(self):
        self.install_default()
        state = self.root / 'var/lib/opticbook4800'
        lock = state / 'scanner.lock'
        inode = lock.stat().st_ino
        guard = state / 'motion-trial.journal'
        guard.mkdir(mode=0o700)
        log = state / 'logs/scanner.log'
        log.write_text('preserved diagnostic')
        self.install_default()
        self.assertEqual(lock.stat().st_ino, inode)
        self.assertTrue(guard.is_dir())
        self.assertEqual(log.read_text(), 'preserved diagnostic')
        with lock.open('r+') as held:
            fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
            result = self.install_default(expect=1)
            self.assertIn('Scanner lock busy', result.stderr)

    def test_insecure_lock_path_is_refused(self):
        self.install_default()
        state = self.root / 'var/lib/opticbook4800'
        lock = state / 'scanner.lock'
        lock.chmod(0o666)
        self.assertIn('Insecure', self.install_default(expect=1).stderr)

    def test_dpkg_owned_backend_refuses_source_install(self):
        (self.state / 'packages').write_text('opticbook4800-sane\n')
        result = self.install_default(expect=1)
        self.assertIn('managed by dpkg', result.stderr)
        self.assertFalse((self.libdir / 'libsane-opticbook4800.so.1').exists())
        self.assertEqual(self.calls(), [])

    def test_rpm_owned_backend_refuses_source_install(self):
        (self.state / 'rpm-installed').touch()
        result = self.install_default(expect=1)
        self.assertIn('managed by RPM', result.stderr)
        self.assertFalse((self.libdir / 'libsane-opticbook4800.so.1').exists())
        self.assertEqual(self.calls(), [])

    def test_unknown_arguments_and_libdir_ambiguity(self):
        self.install('install', '--bogus', expect=2)
        self.install('frobnicate', expect=2)
        (self.root / 'usr/lib/sane').mkdir(parents=True)
        (self.root / 'usr/lib/sane/libsane-test.so.1').write_bytes(b'x')
        result = self.install_default(expect=1)
        self.assertIn('--sane-libdir', result.stderr)
        self.install_default('--sane-libdir', str(self.libdir))
