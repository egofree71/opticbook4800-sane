#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the validator against the failing-libusb synthetic backend only.

The test aliases its exported SANE entry points to the standard ABI names;
this bypasses the system dll loader (which may have a hardware backend).
The production CLI has no such switch and rejects the simulation model.
"""
import argparse
import ctypes as C
import os
from pathlib import Path
import sys
import signal
import threading
import time
import json
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'tests'))
import validate_opticbook4800 as v  # noqa: E402
import scanner_log  # noqa: E402


def run(library, directory, system_dll=False, hangup=False):
    v.select_campaign('partial-platen')
    v.require_console_evidence()  # before the backend library reads its verbosity
    directory = Path(directory)
    state = directory / 'state'
    state.mkdir(mode=0o700)
    conf = directory / 'conf'
    conf.mkdir()
    (conf / 'dll.conf').write_text('opticbook4800\n')
    power = directory / 'power'
    power.write_text('on 0\n')
    os.environ.update(OPTICBOOK4800_SIM_STATE_DIR=str(state),
                      OPTICBOOK4800_SIM_POWER_FILE=str(power),
                      OPTICBOOK4800_SIM_FIRST_MAIN_BULK_MS='1000' if hangup else '150',
                      SANE_CONFIG_DIR=str(conf))
    log = directory / 'native.log'
    with log.open('ab', buffering=0) as output:
        os.dup2(output.fileno(), 1)
        os.dup2(output.fileno(), 2)
        assert b'OpticBook 4800 (SIMULATION, no hardware)' in library.read_bytes(), 'Not a simulation library'
        if system_dll:
            # The caller prepends the simulation directory to LD_LIBRARY_PATH
            # before this subprocess starts. The model check below is mandatory.
            sane = v.Sane()
            lib = sane.lib
        else:
            lib = C.CDLL(str(library))
            names = ('init', 'exit', 'get_devices', 'open', 'close', 'get_option_descriptor',
                     'control_option', 'get_parameters', 'start', 'read', 'cancel', 'set_io_mode')
            for name in names:
                setattr(lib, 'sane_' + name, getattr(lib, 'sane_opticbook4800_' + name))
            lib.sane_strstatus = lambda status: str(status).encode()
            with patch.object(v.C, 'CDLL', return_value=lib):
                sane = v.Sane()
        try:
            try:
                sane.open()
            except v.Failure as exc:
                assert 'simulation refused' in str(exc)
            else:
                raise AssertionError('Production Sane.open did not refuse simulation')
            devices = C.POINTER(C.POINTER(v.Device))()
            sane.check(lib.sane_get_devices(C.byref(devices), 1), 'simulation list')
            assert devices[0] and not devices[1] and devices[0].contents.model == b'OpticBook 4800 (SIMULATION, no hardware)'
            name = devices[0].contents.name
            sane.check(lib.sane_open(name, C.byref(sane.handle)), 'open test simulation')
            if hangup:
                # Only the test harness may bypass real-device admission.
                # Use the production campaign, signal registration, acquisition
                # loop and report writer; deliver a real POSIX signal at main start.
                v.install_signal_handlers()
                journal = state / 'scanner.log'
                sent = threading.Event()
                def send_hangup():
                    deadline = time.monotonic() + 15
                    while time.monotonic() < deadline:
                        if journal.exists() and 'MAIN_SCAN_SENT' in scanner_log.events(journal.read_text(), strict=False):
                            os.kill(os.getpid(), signal.SIGHUP)
                            sent.set()
                            return
                        time.sleep(0.005)
                sender = threading.Thread(target=send_hangup, daemon=True)
                args = argparse.Namespace(campaign='partial-platen', start=1,
                                          previous_report=None, no_usb_capture=True)
                (directory / 'frontend.log').symlink_to(log)
                sender.start()
                try:
                    with (patch.object(v, 'preflight', return_value={}),
                          patch.object(v, 'Sane', return_value=sane),
                          patch.object(sane, 'open'),
                          patch.object(v, 'loaded_backend', return_value=str(library)),
                          patch.object(v, 'confirm', return_value='test only'),
                          patch.object(v, 'JOURNAL', journal)):
                        code = v.campaign(args, directory, sys.stderr)
                    sender.join(timeout=16)
                    report = json.loads((directory / 'report.json').read_text())
                    assert sent.is_set() and code == 1, report
                    assert report['outcome'].startswith('STOPPED:'), report
                    assert report['interrupted'], report
                    assert scanner_log.events(journal)[-1] == 'CANCEL_RESTED', report
                    assert report['steps'][0]['terminal'] == 'CANCEL_RESTED', report
                    assert all(row['status'] == 'NOT_RUN' for row in report['steps'][1:]), report
                    assert not list(directory.glob('*.ppm')), report
                    print('VALIDATION_HANGUP_OK', flush=True)
                finally:
                    # campaign() owns shutdown; avoid a second sane_exit().
                    sane = None
                return
            for step in v.STEPS:
                if step.power_cycle_before:
                    sane.close()
                    power.write_text('on 1\n')
                    sane.check(lib.sane_open(name, C.byref(sane.handle)), 'reopen test simulation')
                if step.gray_reference:
                    gray_step = v.STEPS[step.gray_reference - 1]
                    gray_path = directory / (gray_step.stem + '.pgm')
                    step = v.select_threshold_crop(step, gray_step, gray_path)
                result = {}
                v.acquire(sane, step, step.calibration, directory, log, state / 'scanner.log', result,
                          cold=step.number == 1 or step.power_cycle_before)
                assert result['status'] == 'PENDING_VISUAL', result
                assert result['calibration_observed'] == step.calibration, result
                assert result['terminal'] == ('CANCEL_RESTED' if step.cancel else 'SCAN_RESTED'), result
                if not step.cancel:
                    image = directory / result['image']
                    assert image.stat().st_size == len(v.pnm_header(step)) + step.stride * step.height
                    if step.geometry_reference or step.white_reference:
                        ref = v.STEPS[(step.geometry_reference or step.white_reference)-1]
                        ref_path = directory / (ref.stem + '.ppm')
                        compare = v.compare_partial_geometry if step.geometry_reference else v.compare_partial_shading
                        assert compare(step,ref,ref_path,image)['passed'], step
                    if step.gray_reference:
                        check = v.compare_threshold_crop(step, gray_step, gray_path, image)
                        assert check['passed'], check
                        gray_path.unlink()
                    if not any(step.number in (s.gray_reference,s.geometry_reference,s.white_reference)
                               for s in v.STEPS):
                        image.unlink()  # Keep only the gray reference until it is compared.
                print('VALIDATION_STEP_OK', step.number, flush=True)
        finally:
            if sane is not None:
                sane.shutdown()
    print('VALIDATION_FRONTEND_OK', flush=True)


if __name__ == '__main__':
    run(Path(sys.argv[1]).resolve(), sys.argv[2], '--system-dll' in sys.argv[3:],
        '--hangup' in sys.argv[3:])
