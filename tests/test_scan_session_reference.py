# SPDX-License-Identifier: GPL-2.0-or-later

"""Regression for the shared read-only 300-dpi Windows session profile."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CPP = ROOT / 'tests/sane/scan_session_reference.cpp'


class Session300ReferenceTest(unittest.TestCase):
    @staticmethod
    def build_reference():
        with tempfile.TemporaryDirectory(prefix='opticbook-session-ref-') as tmp:
            executable = Path(tmp) / 'reference'
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                            '-pedantic', str(CPP), '-o', str(executable)],
                           check=True, capture_output=True, text=True)
            output = subprocess.run([str(executable)], check=True,
                                    capture_output=True, text=True).stdout
        rows = [line.split() for line in output.splitlines()]
        assert rows[-1] == ['OPTICBOOK4800_SESSION300_REFERENCE_OK']
        regs = {int(a, 16): int(v, 16) for kind, a, v in rows[:-1]
                if kind == 'REG'}
        afe = {int(a, 16): int(v, 16) for kind, a, v in rows[:-1]
               if kind == 'AFE'}
        return regs, afe

    def test_compiled_reference_and_invariants(self):
        regs, afe = self.build_reference()
        self.assertEqual(len(regs), 107)
        self.assertEqual((regs[0x01], regs[0x02], regs[0x03], regs[0x06]),
                         (0x22, 0x78, 0x10, 0x10))
        self.assertEqual((afe[0], afe[1]), (0x070, 0x080))
        self.assertEqual([afe[i] for i in range(2, 8)], [0] * 6)


if __name__ == '__main__':
    unittest.main()
