# SPDX-License-Identifier: GPL-2.0-or-later

"""Bounded RGB USB port: stage order and refusals.

Synthetic GL845 transport only; nothing here validates the hardware.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scan_path import build  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class ScanUsbPortTest(unittest.TestCase):
    def test_stage_order_and_refusals(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-rgb-usb-port-') as tmp:
            exe = Path(tmp) / 'rgb_usb_port'
            build('scan_usb_port.cpp', exe)
            result = subprocess.run([str(exe)], check=True,
                                    capture_output=True, text=True)
            self.assertIn('OPTICBOOK4800_SCAN_USB_PORT_OK', result.stdout)

    def test_port_has_no_reset_stop_or_reverse_command(self):
        # Software policy: the path has no SCANRESET, no host STOP and no
        # commanded return. REG02.MTRREV (0x04) appears in no stage value.
        text = (ROOT / 'sane/backend/opticbook4800/'
                'opticbook4800_scan_stage_tables.h').read_text()
        import re
        pairs = re.findall(r'\{0x([0-9a-f]{2}), 0x([0-9a-f]{2})\}', text)
        self.assertGreater(len(pairs), 200)
        for address, value in pairs:
            self.assertNotIn(address, ('0e', '0f'))
            if address == '02':
                self.assertEqual(int(value, 16) & 0x84, 0)
        self.assertEqual({v for a, v in pairs if a == '02'},
                         {'78', '18', '00', '10'})
        # Typed profile overrides now live alongside the base batches.
        # They may not introduce an action/reset or a motor-control write.
        overrides = re.findall(r'\{0x([0-9a-f]{2}), 0x[0-9a-f]{2}, 0x[0-9a-f]{2}\}', text)
        self.assertGreater(len(overrides), 30)
        for address in overrides:
            self.assertNotIn(address, ('02', '0e', '0f'))


if __name__ == '__main__':
    unittest.main()
