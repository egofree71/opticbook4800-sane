# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline regressions for the backend's leveled logger."""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
import scanner_log  # noqa: E402

FILE_LINE = re.compile(
    r'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}[+-]\d{4} (\d+) (ERROR|WARN|INFO|DEBUG) ([a-z0-9]+): (.*)')
CONSOLE_LINE = re.compile(r'opticbook4800: (ERROR|WARN|INFO|DEBUG) ([a-z0-9]+): (.*)')

# (level, component, text) for the fixed sequence of tests/usb/log_harness.cpp.
SEQUENCE = [
    ('ERROR', 'test', 'level-error'),
    ('WARN', 'test', 'level-warning'),
    ('INFO', 'test', 'level-info'),
    ('DEBUG', 'test', 'level-debug'),
    ('INFO', 'test', 'file-only'),          # file only: never on the console
    ('INFO', 'test', 'first'),
    ('INFO', 'test', 'second'),
    ('INFO', 'stream', 'partial line'),
    ('ERROR', 'stream', 'marked'),
    ('INFO', 'stream', 'after-marked'),
    ('WARN', 'stream', 'warned'),
    ('INFO', 'stream', 'unterminated'),
    ('INFO', 'test', 'still-attached'),
]
RANK = {'ERROR': 0, 'WARN': 1, 'INFO': 2, 'DEBUG': 3}


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler required')
class LoggerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = Path(cls.tmp.name) / 'log_harness'
        subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                        str(ROOT / 'tests/usb/log_harness.cpp'), '-pthread',
                        '-o', str(cls.exe)], check=True, capture_output=True, text=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_harness(self, setting):
        env = dict(os.environ)
        env.pop('SANE_DEBUG_OPTICBOOK4800', None)
        if setting is not None:
            env['SANE_DEBUG_OPTICBOOK4800'] = setting
        out = Path(self.tmp.name) / ('capture-%s' % (setting or 'unset'))
        for path in (out, Path(str(out) + '.other')):
            path.unlink(missing_ok=True)
        result = subprocess.run([str(self.exe), str(out)], env=env, capture_output=True,
                                text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, 'LOG_HARNESS_OK\n', 'logging wrote to stdout')
        console = []
        for line in result.stderr.splitlines():
            match = CONSOLE_LINE.fullmatch(line)
            self.assertIsNotNone(match, 'malformed console line: %r' % line)
            console.append(match.groups())
        records = scanner_log.lines(out) if out.exists() else []
        self.assertFalse(Path(str(out) + '.other').exists(), 'foreign sink was written')
        return console, records

    def expected_console(self, level):
        pre = [('ERROR', 'test', 'before-attach')]
        rows = [r for r in SEQUENCE if r[2] != 'file-only'] + [('ERROR', 'test', 'after-detach')]
        return [r for r in pre + rows if RANK[r[0]] <= level]

    def test_console_levels(self):
        # Unset, empty or malformed selects warnings: the console is silent while
        # the scanner works normally. Errors are shown at every setting.
        for setting, level in (('0', 0), ('1', 1), ('2', 2), ('3', 3), ('9', 3),
                               (None, 1), ('', 1), ('abc', 1), ('2x', 1), ('-1', 0)):
            with self.subTest(setting=setting):
                console, _ = self.run_harness(setting)
                self.assertEqual(console, self.expected_console(level))

    def test_errors_are_shown_at_every_setting(self):
        for setting in ('0', '1', '2', '3', None, '', 'abc', '-1'):
            with self.subTest(setting=setting):
                console, _ = self.run_harness(setting)
                self.assertIn(('ERROR', 'test', 'level-error'), console)
                self.assertIn(('ERROR', 'stream', 'marked'), console)

    def test_file_keeps_information_level_whatever_the_console_asks(self):
        for setting in ('0', '1', '2', None, '', 'abc'):
            with self.subTest(setting=setting):
                _, records = self.run_harness(setting)
                got = [(lvl, comp, text) for _, _, lvl, comp, text in records]
                self.assertEqual(got, [r for r in SEQUENCE if r[0] != 'DEBUG'])

    def test_debug_reaches_file_only_when_requested(self):
        _, records = self.run_harness('3')
        got = [(lvl, comp, text) for _, _, lvl, comp, text in records]
        self.assertEqual(got, SEQUENCE)

    def test_file_record_format_and_attachment_window(self):
        _, records = self.run_harness('2')
        texts = [text for *_, text in records]
        self.assertNotIn('before-attach', texts)
        self.assertNotIn('after-detach', texts)
        self.assertTrue(records)
        # Every record carries the writing process id.
        out = Path(self.tmp.name) / 'capture-2'
        for line in out.read_text().splitlines():
            self.assertRegex(line, FILE_LINE)
        pids = {pid for _, pid, *_ in records}
        self.assertEqual(len(pids), 1)
        self.assertTrue(pids.pop().isdigit())

    def test_persist_is_file_only(self):
        console, records = self.run_harness('3')
        self.assertNotIn('file-only', [text for *_, text in console])
        self.assertIn('file-only', [text for *_, text in records])


if __name__ == '__main__':
    unittest.main()
