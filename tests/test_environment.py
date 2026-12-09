# SPDX-License-Identifier: GPL-2.0-or-later

"""Verify diagnostic build-id reporting without opening any USB device."""
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which('g++') and sys.platform.startswith('linux'),
                     'Linux and g++ required for ELF and fallback comparison')
class EnvironmentTest(unittest.TestCase):
    def test_build_id_and_fallback(self):
        # Undefining the compiler's ELF macro exercises the diagnostic-only
        # fallback on the same host; this is not a foreign-platform build.
        source = r'''
#include "opticbook4800_environment.h"
#include <cstdio>
int main() {
    char id[96];
    opticbook4800::environment::build_id(id, sizeof id);
    std::puts(id);
    char line[640];
    opticbook4800::environment::describe(line, sizeof line,
                                                "test-revision", "simulation");
    std::puts(line);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            for name, flags, expected in (
                    ('elf', ['-Wl,--build-id=0x0123456789abcdef'], '0123456789abcdef'),
                    ('no-id', ['-Wl,--build-id=none'], 'none'),
                    ('fallback', ['-U__ELF__'], 'unavailable')):
                with self.subTest(name=name):
                    exe = Path(tmp) / name
                    subprocess.run([
                        'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        '-pedantic', '-Wshadow', '-Wconversion', '-Wsign-conversion',
                        '-I', str(ROOT / 'sane/backend/opticbook4800'), '-x', 'c++', '-',
                        '-pthread', *flags, '-o', str(exe)], input=source,
                        text=True, capture_output=True, check=True)
                    result = subprocess.run([str(exe)], check=True, text=True,
                                            capture_output=True, timeout=10)
                    build_id, banner = result.stdout.splitlines()
                    self.assertEqual(build_id, expected)
                    self.assertIn(f'Environment: backend test-revision; build-id {expected};', banner)
                    self.assertIn('libusb simulation; kernel ', banner)


if __name__ == '__main__':
    unittest.main()
