# SPDX-License-Identifier: GPL-2.0-or-later

"""Compile and exercise the captured seven-action 300-dpi RGB workflow."""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BACKEND = ROOT / 'sane/backend/opticbook4800'


@unittest.skipUnless(shutil.which('g++'), 'g++ required')
class CalibrationWorkflowTests(unittest.TestCase):
    def test_seven_ordered_starts_and_two_shading_uploads(self):
        sources = (
            'opticbook4800.cpp', 'opticbook4800_acquisition.cpp',
            'opticbook4800_shading.cpp', 'opticbook4800_calibration.cpp',
            'opticbook4800_calibration_usb.cpp', 'opticbook4800_calibration_control.cpp',
            'opticbook4800_shading_usb.cpp',
        )
        with tempfile.TemporaryDirectory(prefix='opticbook-calibration-workflow-') as temp:
            binary = Path(temp) / 'test'
            command = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                       '-pedantic', '-I' + str(BACKEND),
                       *(str(BACKEND / name) for name in sources),
                       str(ROOT / 'tests/sane/calibration_workflow.cpp'),
                       '-o', str(binary)]
            subprocess.run(command, check=True, capture_output=True, text=True)
            run = subprocess.run([str(binary)], check=True, capture_output=True,
                                 text=True)
            self.assertEqual(run.stdout.strip(), 'OPTICBOOK4800_CALIBRATION_WORKFLOW_OK')


if __name__ == '__main__':
    unittest.main()
