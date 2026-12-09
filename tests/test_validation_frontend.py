# SPDX-License-Identifier: GPL-2.0-or-later

"""Offline orchestration tests; no installed SANE or scanner is opened."""
import argparse
import io
import json
import os
import pty
import select
import signal
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import validate_opticbook4800 as v  # noqa: E402


def console_line(component, text, level='INFO'):
    """A backend console line as written by opticbook4800_log.h."""
    return f'opticbook4800: {level} {component}: {text}'


def file_line(event, level='INFO'):
    """A scanner.log session line as written by opticbook4800_log.h."""
    return f'2026-11-29T00:00:00.000+0100 1 {level} session: {event}'


class FakeSane:
    """Explicit test-only SANE double with separately emitted rest evidence."""
    def __init__(self, step, log, journal, *, behavior='normal', calibration='fresh'):
        self.step, self.log, self.journal = step, log, journal
        self.behavior, self.calibration = behavior, calibration
        self.starts = self.cancels = self.reads = 0
        self.ready = False
        self.rest_at = None

    def events(self, *events):
        with self.log.open('a') as f, self.journal.open('a') as j:
            for event in events:
                f.write(console_line('session', event) + '\n')
                j.write(file_line(event) + '\n')

    def diagnostic(self, line):
        with self.log.open('a') as f:
            f.write(line + '\n')

    def configure(self, _step):
        return self.parameters()

    def parameters(self):
        return v.expected_parameters(self.step)

    def start(self):
        self.starts += 1
        if self.behavior == 'start_error':
            raise v.Failure('SANE start error')
        self.diagnostic(console_line('scan', 'Backend revision: ' + v.REVISION))
        if self.behavior == 'early_no_events':
            v.STOP = True
            return
        self.events('BEGIN_SCAN', 'E1_APPLY', 'E1_READY', 'SESSION_POWERED')
        if self.behavior in ('early_lock', 'early_pre_power'):
            v.STOP = True
            return
        if self.calibration == 'fresh':
            self.events(*v.CAL_EVENTS)
        else:
            self.diagnostic(console_line('scan', 'Calibration: reused (final AFE and shading kept)'))
        if self.behavior != 'partial_cancel':
            self.events('MAIN_SCAN_SENT')
        if self.behavior == 'late_cancel':
            self.events('IMAGE_COMPLETE')

    def nonblocking(self):
        pass

    def cancel(self):
        self.cancels += 1
        if self.behavior in ('early_no_events', 'early_lock', 'early_pre_power'):
            if self.behavior == 'early_lock':
                self.events('LOCK_RESTED')
            elif self.behavior == 'early_pre_power':
                self.events('ABORTED_PREPOWER')
            self.diagnostic(console_line('sane', 'acquisition cancelled; scanner released'))
            return
        self.events('CANCEL_REQUESTED', 'IMAGE_INTERRUPTED', 'CANCEL_RETURNING_HOME', 'HOME_IDLE_OBSERVED', 'CANCEL_RESTED')
        self.diagnostic(console_line('scan', f'Image acquisition interrupted after {self.step.usb-1} bytes'))
        if self.calibration == 'fresh':
            self.diagnostic(console_line('scan', 'Calibration: performed; AFE gains 1 2 3, offsets 0 0 0'))
        self.diagnostic(console_line('sane', 'acquisition cancelled; scanner released'))

    def read(self, _buffer):
        self.reads += 1
        if self.cancels:
            return v.CANCELLED, b''
        if self.behavior == 'io_error':
            self.events('POSITION_UNVERIFIED', 'UNCERTAIN')
            return 9, b''
        if self.behavior == 'interrupt':
            v.STOP = True
            return v.GOOD, b''
        if self.reads == 1:
            if self.behavior == 'partial_cancel':
                self.events('MAIN_SCAN_SENT')
                return v.GOOD, bytes(3)
            if self.behavior != 'late_cancel':
                self.events('IMAGE_COMPLETE')
            length = self.step.stride * self.step.height
            if self.behavior == 'truncated':
                length -= 1
            return v.GOOD, bytes(length)
        if self.behavior != 'no_rest':
            self.events('HOME_IDLE_OBSERVED', 'SCAN_RESTED')
            self.diagnostic(console_line('scan', f'Image acquisition complete: {self.step.usb} bytes'))
            if self.calibration == 'fresh' and self.behavior != 'missing_afe':
                clamped = self.behavior == 'clamped'
                self.diagnostic(console_line(
                    'scan', 'Calibration: performed; AFE gains 1 2 3, offsets 0 0 0' + ('  (CLAMPED: image quality is suspect)' if clamped else ''),
                    'WARN' if clamped else 'INFO'))
            if self.behavior == 'foreign_journal':
                with self.journal.open('a') as f:
                    f.write(file_line('FOREIGN') + '\n')
        return v.EOF, b''

    def check(self, status, operation):
        if status != v.GOOD:
            raise v.Failure(f'{operation}: {status}')


class AcquisitionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)
        self.log, self.journal = self.directory / 'frontend.log', self.directory / 'scanner.log'
        self.log.touch()
        # Old successful evidence must not be used for the current request.
        self.journal.write_text(''.join(
            file_line(e) + '\n' for e in ('MAIN_SCAN_SENT', 'HOME_IDLE_OBSERVED', 'SCAN_RESTED')))
        v.STOP = False
        self.addCleanup(setattr, v, 'STOP', False)
        self.step = v.Step(1, 300, 'Gray', 'fresh', 3, 2, 10)

    def run_step(self, behavior='normal', cancel=False, calibration='fresh', expected='fresh'):
        step = v.Step(1, 300, 'Gray', 'fresh', 3, 2, 10, cancel)
        self.sane = FakeSane(step, self.log, self.journal, behavior=behavior, calibration=calibration)
        self.result = {}
        with patch.object(v, 'POLL', 0.001), patch.object(v, 'REST_DEADLINE', 0.02):
            v.acquire(self.sane, step, expected, self.directory, self.log, self.journal, self.result, cold=True)

    def test_early_stop_before_main(self):
        for behavior, terminal in [('early_no_events', None),
                                   ('early_lock', 'LOCK_RESTED'),
                                   ('early_pre_power', 'ABORTED_PREPOWER')]:
            with self.subTest(behavior=behavior):
                v.STOP = False
                with self.assertRaisesRegex(v.Failure, 'before main acquisition'):
                    self.run_step(behavior)
                self.assertEqual(self.result['terminal'], terminal)
                self.assertEqual(self.sane.cancels, 1)
                self.assertNotIn('verified_rest', self.result)
                (self.directory / '01-300-gray.partial').unlink()

    def test_fresh_summary_requires_afe_line(self):
        with self.assertRaisesRegex(v.Failure, 'verified rest not observed'):
            self.run_step('missing_afe')
        self.assertNotIn('image', self.result)

    def test_clamped_fresh_result_refused(self):
        with self.assertRaisesRegex(v.Failure, 'diagnostic anomaly'):
            self.run_step('clamped')
        self.assertNotIn('image', self.result)

    def test_complete_and_cache_observed(self):
        self.run_step()
        self.assertEqual(self.result['sane_bytes'], 6)
        self.assertEqual(self.result['calibration_observed'], 'fresh')
        self.assertEqual(self.result['terminal'], 'SCAN_RESTED')
        self.assertEqual((self.directory / self.result['image']).read_bytes(), b'P5\n3 2\n255\n' + bytes(6))
        self.assertEqual(self.sane.cancels, 0)

    def test_cancel_once_and_no_image(self):
        self.run_step(cancel=True)
        self.assertEqual(self.sane.cancels, 1)
        self.assertEqual(self.result['terminal'], 'CANCEL_RESTED')
        self.assertEqual(self.result['sane_bytes'], 0)
        self.assertNotIn('image', self.result)
        self.assertFalse(list(self.directory.glob('*.partial')))

    def test_cancel_discards_already_delivered_prefix(self):
        self.run_step('partial_cancel', cancel=True)
        self.assertEqual(self.result['terminal'], 'CANCEL_RESTED')
        self.assertEqual(self.result['sane_bytes'], 3)
        self.assertNotIn('image', self.result)
        self.assertFalse(list(self.directory.glob('*.partial')))

    def test_late_cancel_records_real_full_page_but_fails(self):
        with self.assertRaisesRegex(v.Failure, 'too late'):
            self.run_step('late_cancel', cancel=True)
        self.assertEqual(self.sane.cancels, 0)
        self.assertEqual(self.result['terminal'], 'SCAN_RESTED')
        self.assertTrue((self.directory / self.result['image']).exists())
        self.assertNotIn('status', self.result)

    def test_failed_start_does_not_cancel_or_retry(self):
        with self.assertRaisesRegex(v.Failure, 'start error'):
            self.run_step('start_error')
        self.assertEqual((self.sane.starts, self.sane.cancels), (1, 0))

    def test_unexpected_io_error_no_retry_or_extra_cancel(self):
        with self.assertRaisesRegex(v.Failure, 'read: 9'):
            self.run_step('io_error')
        self.assertEqual((self.sane.starts, self.sane.cancels), (1, 0))
        self.assertFalse(list(self.directory.glob('*.pgm')))

    def test_eof_without_current_rest_is_not_success(self):
        with self.assertRaisesRegex(v.Failure, 'verified rest not observed'):
            self.run_step('no_rest')
        self.assertEqual(self.sane.cancels, 0)
        self.assertFalse(list(self.directory.glob('*.pgm')))
        self.assertTrue(list(self.directory.glob('*.partial')))

    def test_truncated_frame_is_not_published(self):
        with self.assertRaisesRegex(v.Failure, 'Truncated'):
            self.run_step('truncated')
        self.assertFalse(list(self.directory.glob('*.pgm')))

    def test_foreign_journal_event_stops(self):
        with self.assertRaisesRegex(v.Failure, 'journal.*differ'):
            self.run_step('foreign_journal')
        self.assertFalse(list(self.directory.glob('*.pgm')))

    def test_cache_expectation_is_not_evidence(self):
        with self.assertRaisesRegex(v.Failure, 'expected cache, observed fresh'):
            self.run_step(expected='cache')
        self.assertEqual(self.result['calibration_observed'], 'fresh')

    def test_interruption_requests_cancel_once_and_stops(self):
        with self.assertRaisesRegex(v.Failure, 'User interrupted'):
            self.run_step('interrupt')
        self.assertEqual((self.sane.starts, self.sane.cancels), (1, 1))
        self.assertNotIn('image', self.result)

    def test_bilevel_padding_across_chunk_boundary(self):
        step = v.STEPS[12]
        self.assertEqual((step.width, step.height, step.stride, step.depth), (101, 301, 13, 1))
        v.check_padding(step, b'\xff' * 12, 0)
        v.check_padding(step, b'\xf8\xff', 12)
        with self.assertRaisesRegex(v.Failure, 'padding'):
            v.check_padding(step, b'\x01', 12)
        self.assertEqual(v.pnm_header(step), b'P4\n101 301\n')


class ThresholdCropTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.gray = v.Step(12, 301, 'Gray', 'fresh', 18, 8, 10)
        self.bw = v.Step(13, 301, 'Lineart', 'cache', 9, 4, 10,
                         gray_reference=12)
        self.gray_path = Path(self.tmp.name) / 'gray.pgm'
        self.bw_path = Path(self.tmp.name) / 'bw.pbm'
        self.gray_path.write_bytes(v.pnm_header(self.gray) +
                                   (bytes(10) + bytes([255]) * 8) * 8)

    def test_mixed_crop_and_exact_bits(self):
        step = v.select_threshold_crop(self.bw, self.gray, self.gray_path)
        self.assertEqual(step.crop_px, (4, 0, 13, 4))
        self.bw_path.write_bytes(v.pnm_header(step) + b'\xfc\x00' * 4)
        check = v.compare_threshold_crop(step, self.gray, self.gray_path, self.bw_path)
        self.assertTrue(check['passed'])
        self.assertEqual(check['mismatches'], 0)
        for bad in (b'\xff\x80', b'\x00\x00', b'\x03\x80'):
            self.bw_path.write_bytes(v.pnm_header(step) + bad * 4)
            self.assertFalse(v.compare_threshold_crop(step, self.gray, self.gray_path,
                                                      self.bw_path)['passed'])

    def test_uniform_or_truncated_reference_rejected(self):
        for sample in (0, 128, 255):
            self.gray_path.write_bytes(v.pnm_header(self.gray) + bytes([sample]) * 144)
            with self.assertRaisesRegex(v.Failure, 'No mixed-tone'):
                v.select_threshold_crop(self.bw, self.gray, self.gray_path)
        self.gray_path.write_bytes(b'P5\n18 8\n255\n' + bytes(143))
        with self.assertRaisesRegex(v.Failure, 'Invalid reference'):
            v.select_threshold_crop(self.bw, self.gray, self.gray_path)

    def test_near_threshold_variation_is_reported_not_failed(self):
        gray = v.Step(12, 301, 'Gray', 'fresh', 9, 4, 10)
        step = v.select_threshold_crop(self.bw, self.gray, self.gray_path)
        from dataclasses import replace
        step = replace(step, crop_px=(0, 0, 9, 4))
        self.gray_path.write_bytes(v.pnm_header(gray) + bytes([0, 0, 128, 129, 255, 255, 255, 255, 255]) * 4)
        self.bw_path.write_bytes(v.pnm_header(step) + b'\xd0\x00' * 4)
        check = v.compare_threshold_crop(step, gray, self.gray_path, self.bw_path)
        self.assertTrue(check['passed'])
        self.assertEqual(check['mismatches'], 8)

    def test_pixel_edges_round_trip(self):
        den = 254 * 65536
        for pixel in range(3522):
            self.assertEqual((v.pixel_to_fixed(pixel, 301) * 301 * 10 + den // 2) // den,
                             pixel)


class PartialComparisonTests(unittest.TestCase):
    def test_geometry_detects_wrong_vertical_origin(self):
        import random
        rng = random.Random(321)
        full = v.Step(1,300,'Color','fresh',120,100,1)
        crop = v.Step(2,300,'Color','cache',80,70,1,crop_px=(20,10,100,80))
        page = bytes(rng.randrange(256) for _ in range(full.width*full.height*3))
        with tempfile.TemporaryDirectory() as directory:
            a,b = Path(directory)/'page.ppm',Path(directory)/'crop.ppm'
            a.write_bytes(v.pnm_header(full)+page)
            for dy in (0,1,4):
                raw = b''.join(page[((y+dy)*full.width+20)*3:((y+dy)*full.width+100)*3]
                               for y in range(10,80))
                b.write_bytes(v.pnm_header(crop)+raw)
                check = v.compare_partial_geometry(crop,full,a,b)
                self.assertEqual(check['dy_pixels'],dy)
                self.assertEqual(check['dx_pixels'],0)
                self.assertEqual(check['passed'],dy<3)

    def test_shading_detects_periodic_gap_defect(self):
        full = v.Step(1,300,'Color','fresh',252,50,1)
        crop = v.Step(2,300,'Color','cache',126,50,1,crop_px=(63,0,189,50))
        with tempfile.TemporaryDirectory() as directory:
            a,b = Path(directory)/'page.ppm',Path(directory)/'crop.ppm'
            a.write_bytes(v.pnm_header(full)+bytes([220])*full.width*full.height*3)
            for defect in (0,12):
                row = b''.join(bytes([220-defect if x%42==0 else 220])*3
                               for x in range(crop.width))
                b.write_bytes(v.pnm_header(crop)+row*crop.height)
                check = v.compare_partial_shading(crop,full,a,b)
                self.assertEqual(check['passed'],defect==0)


    def test_shading_detects_one_column_offset(self):
        import random
        rng = random.Random(123)
        full = v.Step(1,300,'Color','fresh',2000,50,1)
        crop = v.Step(2,300,'Color','cache',1680,50,1,crop_px=(63,0,1743,50))
        row = b''.join(bytes([220 + rng.choice((-2,2))])*3 for _ in range(full.width))
        with tempfile.TemporaryDirectory() as directory:
            a,b = Path(directory)/'page.ppm',Path(directory)/'crop.ppm'
            a.write_bytes(v.pnm_header(full)+row*full.height)
            for shift in (0,1):
                part = row[(63+shift)*3:(1743+shift)*3]
                b.write_bytes(v.pnm_header(crop)+part*crop.height)
                result = v.compare_partial_shading(crop,full,a,b)
                self.assertEqual(result['passed'],shift==0)
                for channel in result['channels']:
                    self.assertLessEqual(abs(channel['mean']),5)
                    self.assertLessEqual(channel['p95_abs'],8)
                    self.assertLessEqual(channel['phase_range'],3)
                    self.assertEqual(channel['highpass_p95']<=2,shift==0)


class JournalTests(unittest.TestCase):
    def test_creation_rotation_and_truncation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scanner.log'
            cursor = v.Journal(path)
            path.write_text(file_line('NEW') + '\n')
            self.assertEqual(cursor.appended(), ['NEW'])
            cursor = v.Journal(path)
            path.rename(path.with_name('scanner.log.1'))
            path.write_text(file_line('ROTATED') + '\n')
            self.assertEqual(cursor.appended(), ['ROTATED'])
            cursor = v.Journal(path)
            path.write_text('X')
            with self.assertRaisesRegex(v.Failure, 'truncated'):
                cursor.appended()

    def test_unrecognized_rotation_and_partial_line(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scanner.log'
            path.write_text(file_line('OLD') + '\n')
            cursor = v.Journal(path)
            path.rename(path.with_name('unknown'))
            path.write_text(file_line('NEW') + '\n')
            with self.assertRaisesRegex(v.Failure, 'rotation'):
                cursor.appended()
            cursor = v.Journal(path)
            with path.open('a') as f:
                f.write('partial')
            with self.assertRaisesRegex(v.Failure, 'incomplete'):
                cursor.appended()

    def test_tail_does_not_parse_incomplete_or_old_event(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'frontend.log'
            path.write_text(console_line('session', 'SCAN_RESTED') + '\n')
            cursor = v.Tail(path)
            with path.open('a') as f:
                f.write(console_line('session', 'MAIN_'))
            cursor.poll(time.monotonic())
            self.assertEqual(cursor.events, [])
            with path.open('a') as f:
                f.write('SCAN_SENT\n')
            cursor.poll(time.monotonic())
            self.assertEqual(cursor.events, ['MAIN_SCAN_SENT'])


class CampaignTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)
        (self.directory / 'frontend.log').touch()
        self.library = self.directory / 'lib.so'
        self.library.write_bytes(b'test binary')
        self.sane = Mock()
        self.console = io.StringIO()
        self.calls = []
        self.capture = Mock()
        self.failure_at = None
        self.bad_threshold = False
        v.STOP = False
        self.addCleanup(setattr, v, 'STOP', False)

    def acquire(self, sane, step, expected, directory, log, journal, result, cold=False,
                campaign_origin=None):
        self.calls.append((step.number, expected, cold))
        if step.number == self.failure_at:
            raise v.Failure('injected fault')
        if step.number == 12:
            # Fixed target: dark left half of each line, light right half.
            (directory / (step.stem + '.pgm')).write_bytes(v.pnm_header(step) +
                (bytes(step.width // 2) + bytes([255]) * (step.width - step.width // 2)) * step.height)
        if step.gray_reference:
            x0, _, _, _ = step.crop_px
            bits = bytearray(step.stride)
            for x in range(step.width):
                if not self.bad_threshold and x0 + x < v.STEPS[11].width // 2:
                    bits[x // 8] |= 0x80 >> (x % 8)
            result['image'] = step.stem + '.pbm'
            (directory / result['image']).write_bytes(v.pnm_header(step) + bits * step.height)
        result.update(campaign_offset=step.number * 10.0,
                      event_seconds={'CANCEL_RESTED' if step.cancel else 'SCAN_RESTED': 8.0},
                      status='PENDING_VISUAL', calibration_observed=expected,
                      terminal='CANCEL_RESTED' if step.cancel else 'SCAN_RESTED',
                      sane_bytes=0 if step.cancel else step.stride * step.height)

    def run_campaign(self, start=1, previous=None, capture=True):
        args = argparse.Namespace(campaign='custom-resolutions', start=start,
                                  previous_report=previous, no_usb_capture=not capture)
        with patch.object(v, 'preflight', return_value={}), patch.object(v, 'Sane', return_value=self.sane), \
             patch.object(v, 'loaded_backend', return_value=str(self.library)), patch.object(v, 'confirm', return_value='observed'), \
             patch.object(v, 'capture_command', self.capture), patch.object(v, 'acquire', side_effect=self.acquire), \
             patch.object(v.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0, 'No capture running.\n', '')):
            code = v.campaign(args, self.directory, self.console)
        return code, json.loads((self.directory / 'report.json').read_text())

    def test_complete_order_two_sessions_and_two_capture_segments(self):
        code, report = self.run_campaign()
        self.assertEqual(code, 0)
        self.assertEqual([c[0] for c in self.calls], list(range(1, 23)))
        self.assertEqual([c[0] for c in self.calls if c[2]], [1, 3])
        self.assertEqual(self.sane.open.call_count, 2)
        self.assertEqual(self.sane.close.call_count, 1)
        self.assertEqual(self.sane.shutdown.call_count, 1)
        self.assertEqual([c.args[0] for c in self.capture.call_args_list], ['start', 'stop', 'start', 'stop'])
        self.assertEqual(report['outcome'], 'COMPLETE')
        self.assertTrue(all(r['status'] == 'PASS' for r in report['steps']))
        self.assertEqual(report['steps'][1]['next_start_delay'], 2.0)
        self.assertNotIn('next_start_delay', report['steps'][0])

    def test_threshold_failure_preserves_image_and_stops(self):
        self.bad_threshold = True
        code, report = self.run_campaign(capture=False)
        self.assertEqual(code, 1)
        self.assertEqual(self.calls[-1][0], 13)
        row = report['steps'][12]
        self.assertEqual(row['status'], 'FAILED')
        self.assertFalse(row['threshold_check']['passed'])
        self.assertTrue((self.directory / row['image']).exists())
        self.assertEqual(report['steps'][13]['status'], 'NOT_RUN')

    def test_resume_from_threshold_uses_previous_gray_image(self):
        self.run_campaign(capture=False)
        prior = json.loads((self.directory / 'report.json').read_text())
        path = self.directory / 'prior.json'
        path.write_text(json.dumps(prior))
        (self.directory / 'sane-config' / 'dll.conf').unlink()
        (self.directory / 'sane-config').rmdir()
        self.calls.clear()
        code, report = self.run_campaign(start=13, previous=path, capture=False)
        self.assertEqual(code, 0)
        self.assertEqual(self.calls[0], (13, 'fresh', True))
        self.assertTrue(report['steps'][12]['threshold_check']['passed'])

    def test_legacy_report_cannot_bypass_mixed_threshold_check(self):
        self.run_campaign(capture=False)
        prior = json.loads((self.directory / 'report.json').read_text())
        del prior['steps'][12]['threshold_check']
        path = self.directory / 'prior.json'
        path.write_text(json.dumps(prior))
        self.calls.clear()
        self.sane.reset_mock()
        code, report = self.run_campaign(start=14, previous=path, capture=False)
        self.assertEqual(code, 1)
        self.assertIn('lacks mixed-tone threshold proof', report['outcome'])
        self.assertEqual(self.calls, [])
        self.sane.open.assert_not_called()

    def test_fault_stops_remaining_steps_and_leaves_capture(self):
        self.failure_at = 8
        code, report = self.run_campaign()
        self.assertEqual(code, 1)
        self.assertEqual([c[0] for c in self.calls], list(range(1, 9)))
        self.assertEqual(report['steps'][7]['status'], 'FAILED')
        self.assertTrue(all(r['status'] == 'NOT_RUN' for r in report['steps'][8:]))
        self.assertTrue(report['capture_may_still_be_running'])
        self.assertEqual([c.args[0] for c in self.capture.call_args_list], ['start', 'stop', 'start'])
        self.sane.shutdown.assert_called_once()

    def test_resume_without_history_refuses_before_open(self):
        code, report = self.run_campaign(start=8, capture=False)
        self.assertEqual(code, 1)
        self.assertEqual(self.calls, [])
        self.sane.open.assert_not_called()
        self.assertIn('--from 1', report['outcome'])

    def test_resume_contiguous_history_and_cache_adjustment(self):
        self.run_campaign(capture=False)
        prior = json.loads((self.directory / 'report.json').read_text())
        path = self.directory / 'prior.json'
        path.write_text(json.dumps(prior))
        (self.directory / 'sane-config' / 'dll.conf').unlink()
        (self.directory / 'sane-config').rmdir()
        self.calls.clear()
        code, report = self.run_campaign(start=8, previous=path, capture=False)
        self.assertEqual(code, 0)
        self.assertEqual(self.calls[0], (8, 'fresh', True))
        self.assertNotIn('next_start_delay', report['steps'][7])
        self.assertEqual(report['steps'][8]['next_start_delay'], 2.0)
        self.assertIn('calibration_adjustment', report['steps'][7])

    def test_resume_with_gap_refuses_before_open(self):
        self.run_campaign(capture=False)
        prior = json.loads((self.directory / 'report.json').read_text())
        prior['steps'][5]['status'] = 'NOT_RUN'
        path = self.directory / 'prior.json'
        path.write_text(json.dumps(prior))
        self.calls.clear()
        self.sane.reset_mock()
        code, report = self.run_campaign(start=8, previous=path, capture=False)
        self.assertEqual(code, 1)
        self.assertEqual(self.calls, [])
        self.sane.open.assert_not_called()
        self.assertIn('--from 6', report['outcome'])

    def test_cancellation_resume_without_previous_report_refuses_before_open(self):
        code, report = self.run_campaign(start=19, capture=False)
        self.assertEqual(code, 1)
        self.assertEqual(self.calls, [])
        self.sane.open.assert_not_called()
        self.assertIn('previous passing report', report['outcome'])

    def test_confirmation_discards_typeahead(self):
        # A real canonical PTY, not a mocked select/readline. Fresh input is
        # written only when the question has been flushed to the console.
        for fresh, expected in ((b'n\n', None), (b'NO\n', None),
                                (b'\n', None), (b'\x04', None),
                                (b'maybe\n', None), (b'yesterday\n', None),
                                (b'y\n', ''), (b'Y\n', ''),
                                (b'yes\n', ''), (b'YES note\n', 'note'),
                                (b'YeS measured 100 mm\n', 'measured 100 mm'),
                                (b'y note\n', 'note')):
            with self.subTest(fresh=fresh):
                master, slave = pty.openpty()
                try:
                    with os.fdopen(slave, 'r') as stdin:
                        os.write(master, b'y stale\n')
                        self.assertTrue(select.select([stdin], [], [], 1)[0])
                        console = Mock()
                        console.flush.side_effect = lambda: os.write(master, fresh)
                        with patch.object(v.sys, 'stdin', stdin):
                            if expected is None:
                                with self.assertRaises(v.Failure):
                                    v.confirm(console, 'confirm')
                            else:
                                self.assertEqual(v.confirm(console, 'confirm'), expected)
                        self.assertIn('[y/N]', ''.join(
                            c.args[0] for c in console.write.call_args_list))
                finally:
                    os.close(master)

    def test_noninteractive_confirmation_refused(self):
        with patch.object(v.sys, 'stdin', io.StringIO('YES\n')):
            with self.assertRaises(v.Failure):
                v.confirm(self.console, 'confirm')

    def test_signal_handlers_only_request_stop(self):
        with patch.object(v.signal, 'signal') as register:
            v.install_signal_handlers()
        self.assertEqual([c.args for c in register.call_args_list],
                         [(sig, v.interrupt) for sig in (signal.SIGINT, signal.SIGTERM,
                                                        signal.SIGHUP, signal.SIGQUIT)])
        v.interrupt(signal.SIGHUP, None)
        self.assertTrue(v.STOP)

    def test_console_failure_during_shutdown_preserves_report(self):
        self.failure_at = 8
        # The progress notices work until an acquisition fails. The console
        # then disappears, including during the exception/finally paths.
        console = Mock()
        def write(text):
            if len(self.calls) >= self.failure_at:
                raise OSError('terminal disconnected')
        console.write.side_effect = write
        self.console = console
        code, report = self.run_campaign()
        self.assertEqual(code, 1)
        self.assertEqual(report['steps'][7]['status'], 'FAILED')
        self.assertTrue(report['capture_may_still_be_running'])
        self.assertTrue((self.directory / 'report.md').is_file())
        self.sane.shutdown.assert_called_once()

    def test_scenario_only_does_not_load_sane(self):
        p = subprocess.run([str(ROOT / 'tools/validate_opticbook4800.sh'), '--list'], text=True, capture_output=True, check=True)
        self.assertEqual(len(p.stdout.splitlines()), 22)
        self.assertEqual(p.stdout.count('CANCEL'), 2)


if __name__ == '__main__':
    unittest.main()
