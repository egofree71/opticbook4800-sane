# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the production libusb timing contract against a recording fake."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class UsbTransportTests(unittest.TestCase):
    def test_libusb_transport_pauses_after_every_control_in(self):
        with tempfile.TemporaryDirectory(prefix='opticbook-usb-pacing-') as tmp:
            exe = Path(tmp) / 'pacing_harness'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-DOPTICBOOK4800_ENABLE_SCAN300_USB',
                '-I', str(ROOT / 'tests/usb'),
                str(ROOT / 'tests/usb/scan_usb_pacing_harness.cpp'),
                str(BACKEND / 'opticbook4800_usb_transport.cpp'),
                '-pthread', '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('OPTICBOOK4800_USB_PACING_OK 6 control-IN gaps >= 100 us',
                          result.stdout)

    def test_refused_claim_is_a_dedicated_retryable_refusal(self):
        # The backend retries a busy interface only on ScannerClaimFailed, not
        # on message text; it stays a runtime_error with the unchanged message,
        # permission errors keep their own type, and the handle is closed.
        with tempfile.TemporaryDirectory(prefix='opticbook-usb-claim-') as tmp:
            exe = Path(tmp) / 'claim_harness'
            subprocess.run([
                'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
                '-DOPTICBOOK4800_ENABLE_SCAN300_USB',
                '-I', str(ROOT / 'tests/usb'),
                str(ROOT / 'tests/usb/claim_failure_harness.cpp'),
                str(BACKEND / 'opticbook4800_usb_transport.cpp'),
                '-pthread', '-o', str(exe)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(result.stdout, 'CLAIM_FAILURE_OK\n')
