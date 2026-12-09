# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline integration of ordered scan stages with exact image reception."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class ScanPipelineTests(unittest.TestCase):
    def test_end_to_end_candidate_and_failures(self):
        sources = [
            'opticbook4800_scan_pipeline.cpp',
            'opticbook4800_scan_observer.cpp',
            'opticbook4800_image_usb.cpp',
            'opticbook4800_bulk_source.cpp',
            'opticbook4800_acquisition.cpp',
            'opticbook4800.cpp',
        ]
        with tempfile.TemporaryDirectory(prefix='opticbook-scan300-') as directory:
            binary = Path(directory) / 'test'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-I' + str(BACKEND),
                *(str(BACKEND / source) for source in sources),
                str(ROOT / 'tests/sane/scan_pipeline.cpp'),
                '-pthread', '-o', str(binary),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(binary)], check=True, capture_output=True,
                                    text=True)
            self.assertEqual(result.stdout.strip(),
                             'OPTICBOOK4800_SCAN300_AUDIT_CANDIDATE_OK')

    def test_no_live_stage_implementation(self):
        text = (BACKEND / 'opticbook4800_scan_pipeline.cpp').read_text()
        self.assertNotIn('libusb_', text)
        self.assertNotIn('write_register', text)
        self.assertNotIn('REG0F', text)
        self.assertNotIn('SCANRESET', text)
        self.assertNotIn('AGOHOME', text)


if __name__ == '__main__':
    unittest.main()
