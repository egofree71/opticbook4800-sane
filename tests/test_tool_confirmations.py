# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the build prompt without invoking a compiler or touching USB."""
import os
from pathlib import Path
import pty
import select
import subprocess
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / 'tools/build_sane_backend.sh'


class BuildConfirmationTests(unittest.TestCase):
    def test_hardware_build_confirmation(self):
        # Stop at the first dependency check, before compiling anything.
        with tempfile.TemporaryDirectory() as directory:
            marker = Path(directory) / 'pkg-config'
            marker.write_text('#!/bin/sh\necho dependency-check >&2\nexit 1\n')
            marker.chmod(0o755)
            env = dict(os.environ, PATH=directory + ':' + os.environ['PATH'])
            for answer, accepted in (
                (b'y\n', True), (b'Y\n', True), (b'yes\n', True),
                (b'YeS\n', True), (b'n\n', False), (b'\n', False),
                (b'\x04', False), (b'oui\n', False), (b'y extra\n', False),
            ):
                with self.subTest(answer=answer):
                    master, slave = pty.openpty()
                    try:
                        with subprocess.Popen(
                            ['bash', str(BUILD), '--hardware'], stdin=slave,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            env=env,
                        ) as process:
                            try:
                                output = b''
                                deadline = time.monotonic() + 5
                                while b'[y/N] ' not in output:
                                    remaining = deadline - time.monotonic()
                                    self.assertGreater(remaining, 0, output)
                                    self.assertTrue(select.select(
                                        [process.stdout], [], [], remaining)[0])
                                    chunk = os.read(process.stdout.fileno(), 4096)
                                    self.assertTrue(chunk, output)
                                    output += chunk
                                os.write(master, answer)
                                output += process.communicate(timeout=5)[0]
                                self.assertEqual(process.returncode, 1, output)
                                self.assertEqual(b'dependency-check' in output,
                                                 accepted, output)
                                self.assertEqual(b'Nothing built.' in output,
                                                 not accepted, output)
                            finally:
                                if process.poll() is None:
                                    process.kill()
                    finally:
                        os.close(master)
                        os.close(slave)

    def test_hardware_build_refuses_noninteractive_input(self):
        result = subprocess.run(['bash', str(BUILD), '--hardware'],
                                input=b'y\n', capture_output=True, timeout=5)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(b'interactive confirmation', result.stderr)
