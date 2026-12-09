# SPDX-License-Identifier: GPL-2.0-or-later

"""Check the bounded image AHB/bulk bridge with simulated USB only."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class ImageUsbBridgeTests(unittest.TestCase):
    def _compile_run(self, sources, expected):
        with tempfile.TemporaryDirectory(prefix='opticbook-image-usb-') as folder:
            binary = Path(folder) / 'test'
            command = [
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(BACKEND), '-I' + str(ROOT / 'tests/usb'),
                *(str(s) for s in sources), '-pthread', '-o', str(binary),
            ]
            subprocess.run(command, check=True, text=True, capture_output=True)
            result = subprocess.run([str(binary)], check=True, text=True,
                                    capture_output=True)
            self.assertEqual(result.stdout.strip(), expected)

    def test_ahb_to_full_scan_session(self):
        self._compile_run((
            BACKEND / 'opticbook4800_image_usb.cpp',
            BACKEND / 'opticbook4800_bulk_source.cpp',
            BACKEND / 'opticbook4800_acquisition.cpp',
            ROOT / 'tests/sane/image_usb_bridge.cpp',
        ), 'OPTICBOOK4800_IMAGE_USB_BRIDGE_OK')

if __name__ == '__main__':
    unittest.main()
