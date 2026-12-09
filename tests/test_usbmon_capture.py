#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline checks of tools/usbmon_capture.sh (no capture is started)."""

from pathlib import Path
import shutil
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'tools/usbmon_capture.sh'


@unittest.skipUnless(shutil.which('bash'), 'bash required')
class UsbmonCaptureScriptTests(unittest.TestCase):
    def test_syntax_and_usage(self):
        subprocess.run(['bash', '-n', str(SCRIPT)], check=True)
        for args in ([], ['start'], ['bogus'], ['stop', 'extra']):
            result = subprocess.run(['bash', str(SCRIPT), *args], capture_output=True, text=True)
            self.assertEqual(result.returncode, 2, args)
            self.assertIn('Usage:', result.stderr)

    def test_never_talks_to_the_scanner_and_stays_private(self):
        text = SCRIPT.read_text()
        for forbidden in ('libusb', 'opticbook4800_scan300', 'scanimage', 'usb_modeswitch',
                          '/dev/bus/usb', 'git add', 'rm -rf'):
            self.assertNotIn(forbidden, text)
        self.assertIn('umask 077', text)
        self.assertIn('chmod 0700 "$dir/usbmon"', text)
        self.assertIn('chmod 0600 "$file"', text)
        self.assertIn('== 07b3 &&', text)
        self.assertIn('== 1301 ]]', text)
        self.assertIn("refusing to guess", text)
        self.assertIn('kill -INT', text)
        self.assertIn('.pcap"', text)
        self.assertIn('*.pcap', (ROOT / '.gitignore').read_text().splitlines())


if __name__ == '__main__':
    unittest.main()
