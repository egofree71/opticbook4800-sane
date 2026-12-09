#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

"""Physical validation frontend using only the installed standard SANE API.

The scenario is an independent reference, not a calculation using driver code.
All native diagnostics go to a private file; the console remains interactive.
"""
import argparse
import ctypes as C
import datetime as dt
import grp
import hashlib
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import sys
import termios
import time
from dataclasses import dataclass, replace

ROOT = Path(__file__).resolve().parents[1]
REVISION = 'opticbook4800-scan 2026-12-02 adaptive-threshold-exact'
JOURNAL = Path('/var/lib/opticbook4800/logs/scanner.log')
GOOD, CANCELLED, EOF = 0, 2, 5
# Public SANE constants used by this minimal binding (not device registers).
ACTION_GET, ACTION_SET = 0, 1
TYPE_BOOL, TYPE_INT, TYPE_FIXED, TYPE_STRING = range(4)
CAP_SOFT_SELECT, CAP_INACTIVE, INFO_INEXACT = 1, 32, 1
CONSTRAINT_RANGE = 1
FRAME_GRAY, FRAME_RGB = 0, 1
POLL = 0.025  # Observation cadence, not a motor delay.
SCAN_DEADLINE = 600  # Host watchdog, never a forced hardware stop.
REST_DEADLINE = 90
CAL_EVENTS = [f'CAL_LINE_{n}_SENT' for n in range(1, 6)] + ['CAL_DARK_SENT', 'CAL_BRIGHT_SENT']
STOP = False
BW_THRESHOLD = 129
BW_MARGIN = 16
BW_MIN_CLASS_PERCENT = 5
BW_MAX_STABLE_ERROR_PERCENT = 2


@dataclass(frozen=True)
class Step:
    number: int
    dpi: int
    mode: str
    calibration: str
    width: int
    height: int
    usb: int
    cancel: bool = False
    power_cycle_before: bool = False
    crop_px: tuple = ()  # Half-open pixel edges (x0, y0, x1, y1).
    gray_reference: int = 0
    requires_all_previous: bool = False
    geometry_reference: int = 0
    white_reference: int = 0
    cancel_at: str = 'MAIN_SCAN_SENT'

    @property
    def depth(self):
        return 1 if self.mode == 'Lineart' else 8

    @property
    def stride(self):
        if self.depth == 1:
            return (self.width + 7) // 8
        return self.width * (3 if self.mode == 'Color' else 1)

    @property
    def stem(self):
        return f'{self.number:02d}-{self.dpi}-{dict(Color="rgb", Gray="gray").get(self.mode, "bw")}'


# Values transcribed from the independent audit cleanup report, section 4.
STEPS = (
    Step(1, 300, 'Color', 'fresh', 2550, 3510, 26950950),
    Step(2, 300, 'Color', 'cache', 2550, 3510, 26950950),
    Step(3, 150, 'Color', 'fresh', 1275, 1755, 13486044, power_cycle_before=True),
    Step(4, 125, 'Gray', 'fresh', 1062, 1462, 4480036),
    Step(5, 150, 'Gray', 'cache', 1275, 1755, 4480036),
    Step(6, 250, 'Color', 'fresh', 2125, 2925, 26950950),
    Step(7, 600, 'Color', 'fresh', 5100, 7020, 107788500),
    Step(8, 450, 'Color', 'cache', 3825, 5265, 80845200),
    Step(9, 400, 'Color', 'cache', 3400, 4680, 71864100),
    Step(10, 600, 'Color', 'cache', 5100, 7020, 107788500),
    Step(11, 301, 'Color', 'cache', 2558, 3521, 54085500),
    Step(12, 301, 'Gray', 'fresh', 2558, 3521, 17962200),
    Step(13, 301, 'Lineart', 'cache', 101, 301, 17962200, gray_reference=12),
    Step(14, 900, 'Gray', 'fresh', 7650, 10530, 107457000),
    Step(15, 601, 'Gray', 'cache', 5108, 7031, 71767200),
    Step(16, 601, 'Color', 'fresh', 5108, 7031, 216066600),
    Step(17, 1200, 'Color', 'cache', 10200, 14040, 431245800),
    Step(18, 1200, 'Gray', 'fresh', 10200, 14040, 143259000),
    Step(19, 301, 'Color', 'fresh', 2558, 3521, 54085500,
         cancel=True, requires_all_previous=True),
    Step(20, 301, 'Color', 'fresh', 2558, 3521, 54085500),
    Step(21, 601, 'Color', 'fresh', 5108, 7031, 216066600, True),
    Step(22, 601, 'Color', 'fresh', 5108, 7031, 216066600),
)
CHECKPOINTS = {
    4: 'Check X150 RGB (03): normal lamp/movement, geometry and binding edge.',
    7: 'Inspect 04–06: gray X150 and RGB250, HOME/idle; next is Speed2 (600).',
    11: 'Inspect 07–10: no abnormal motion or lost steps; measure vertical scale at 400. Next is 301 RGB, faster Speed2.',
    12: 'Inspect 11: 301 RGB geometry/vertical scale and normal motor before 301 gray.',
    14: 'Inspect 12–13: 301 gray vertical scale, automatically selected mixed-tone odd-width threshold crop. Next is Speed1 (900 gray).',
    15: 'Inspect 14: normal Speed1 motion and gray900 image before faster 601 gray.',
    16: 'Inspect 15: 601 gray scale and motion; next 601 RGB has a new BUFSEL condition. Watch continuously.',
    17: 'Inspect 16: 601 RGB scale, color edges, no repeated reverse motion before RGB1200.',
    19: 'Inspect ALL normal pages 01–18, especially 1200 RGB/gray: no combing, double edges or abnormal fringes. Confirm geometry, HOME and no unresolved anomaly before cancellations.',
    20: 'Verify physical HOME and idle after cancellation 19 before its fresh restart.',
    21: 'Inspect 20 and confirm normal movement/HOME; next is the 601 RGB cancellation.',
    22: 'Verify physical HOME and idle after cancellation 21 before its fresh restart.',
}

# Independent fixed fixtures: raw dimensions use global sampling intervals,
# CCD guards, even raw widths and the documented BUFSEL widening (1200 RGB, 5197 -> 5218).
# See DEVELOPMENT.md, Partial-platen acquisition.
PARTIAL_REVISION = 'opticbook4800-scan 2026-12-05 host-polling'
PARTIAL_STEPS = (
    Step(1, 300, 'Color', 'fresh', 2550, 3510, 26950950),
    Step(2, 300, 'Color', 'cache', 150, 150, 73350,
         crop_px=(0, 0, 150, 150), geometry_reference=1),
    Step(3, 300, 'Color', 'cache', 351, 271, 299904,
         crop_px=(973, 1501, 1324, 1772), geometry_reference=1),
    Step(4, 300, 'Color', 'cache', 2550, 360, 2853450,
         crop_px=(0, 3150, 2550, 3510), geometry_reference=1),
    Step(5, 300, 'Color', 'fresh', 2550, 360, 2853450,
         power_cycle_before=True, crop_px=(0, 3150, 2550, 3510), geometry_reference=1),
    Step(6, 600, 'Color', 'fresh', 5100, 7020, 107788500),
    Step(7, 600, 'Color', 'cache', 300, 300, 292500,
         crop_px=(4800, 6720, 5100, 7020), geometry_reference=6),
    Step(8, 1200, 'Gray', 'fresh', 601, 601, 364812,
         crop_px=(9001, 13200, 9602, 13801)),
    Step(9, 900, 'Gray', 'cache', 452, 451, 275424,
         crop_px=(31, 5000, 483, 5451)),
    Step(10, 601, 'Color', 'fresh', 321, 329, 693588,
         crop_px=(31, 2971, 352, 3300)),
    Step(11, 1200, 'Color', 'cache', 5197, 601, 10237716,
         crop_px=(100, 200, 5297, 801)),
    Step(12, 301, 'Color', 'fresh', 1450, 900, 7929864, cancel=True,
         crop_px=(50, 1900, 1500, 2800), cancel_at='POSITION_FEED_SENT',
         requires_all_previous=True),
    Step(13, 301, 'Color', 'fresh', 1450, 900, 7929864,
         crop_px=(50, 1900, 1500, 2800)),
    Step(14, 301, 'Color', 'cache', 1450, 900, 7929864, cancel=True,
         crop_px=(50, 1900, 1500, 2800)),
    Step(15, 301, 'Color', 'fresh', 1450, 900, 7929864,
         crop_px=(50, 1900, 1500, 2800)),
    Step(16, 300, 'Color', 'fresh', 2550, 300, 2394450,
         crop_px=(0, 0, 2550, 300)),
    Step(17, 300, 'Color', 'cache', 450, 300, 422550,
         crop_px=(975, 0, 1425, 300), white_reference=16),
    Step(18, 300, 'Color', 'cache', 450, 300, 422550,
         crop_px=(2100, 0, 2550, 300), white_reference=16),
)

PARTIAL_CHECKPOINTS = {
    2: 'Check full reference: ruler/text/grid features across the entire platen, especially the four corners. Do not move the target until step 16.',
    4: 'Inspect short and middle crops; next is the long direct positioning feed.',
    6: 'Inspect both far 300 dpi scans, their geometry checks and normal HOME.',
    8: 'Inspect the Speed2 bottom-right crop. Next is long positioning with Speed1 gray.',
    10: 'Inspect high-resolution parity and sharpness. Next: Speed1 RGB custom and BUFSEL expansion.',
    12: 'Confirm all preceding scans and HOME. Next: deferred cancellation during positioning.',
    13: 'Physically check HOME and idle after the positioning cancellation.',
    14: 'Check restart, then cancel during the partial main scan.',
    15: 'Physically check HOME and idle after the image cancellation.',
    16: 'At verified HOME/idle, replace the textured target with a uniform matte white/off-white sheet covering the full width. Keep it fixed for steps 16–18.',
}


def select_campaign(name):
    """Retain the older campaign for its original revision; activate new fixtures."""
    global STEPS, CHECKPOINTS, REVISION
    if name == 'partial-platen':
        STEPS, CHECKPOINTS, REVISION = PARTIAL_STEPS, PARTIAL_CHECKPOINTS, PARTIAL_REVISION


class Failure(RuntimeError):
    pass


def require_console_evidence():
    """Make the backend print its complete transcript (register dumps included).

    The campaign judges the console stream, which the backend keeps silent by
    default. A level the operator set at information or above is respected;
    anything lower or malformed is raised to debug. Call before the DLL loads:
    the backend reads the variable once.
    """
    try:
        level = int(os.environ.get('SANE_DEBUG_OPTICBOOK4800', ''))
    except ValueError:
        level = -1
    if level < 2:
        os.environ['SANE_DEBUG_OPTICBOOK4800'] = '3'


def require(condition, message):
    if not condition:
        raise Failure(message)


def now():
    return dt.datetime.now().astimezone().isoformat(timespec='seconds')


def interrupt(_sig, _frame):
    # Never call SANE or throw in a signal handler. The acquisition loop owns it.
    global STOP
    STOP = True


def install_signal_handlers():
    """Request a cooperative stop even if the controlling terminal disappears."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT):
        signal.signal(sig, interrupt)


def console_notice(console, message):
    """Best-effort shutdown notice; terminal loss must not lose the report."""
    try:
        print(message, file=console, flush=True)
    except OSError:
        pass


def confirm(console, question):
    require(not STOP, 'Interrupted')
    require(sys.stdin.isatty(), 'Interactive terminal required for confirmation')
    fd = sys.stdin.fileno()
    require(termios.tcgetattr(fd)[3] & termios.ICANON,
            'Canonical terminal input required for confirmation')
    # Reject type-ahead from an acquisition or an earlier checkpoint. Use the
    # descriptor directly so Python's text buffer cannot retain old answers.
    termios.tcflush(fd, termios.TCIFLUSH)
    print(question + '\n[y/N] ', file=console, end='', flush=True)
    while not STOP and not select.select([fd], [], [], 0.2)[0]:
        pass
    require(not STOP, 'Interrupted at confirmation')
    raw = os.read(fd, 4096)
    require(raw.endswith(b'\n'), 'Incomplete confirmation or end of input')
    answer = raw.decode(errors='replace').strip().split(maxsplit=1)
    require(not STOP and answer and answer[0].lower() in ('y', 'yes'),
            'Human confirmation refused or interrupted')
    return answer[1] if len(answer) == 2 else ''


# Standard SANE 1.x ABI: SANE_Word, SANE_Int, SANE_Bool and enums are 32-bit.
class Range(C.Structure):
    _fields_ = [(name, C.c_int) for name in ('min', 'max', 'quant')]


class Constraint(C.Union):
    _fields_ = [('range', C.POINTER(Range)), ('word_list', C.POINTER(C.c_int)),
                ('string_list', C.POINTER(C.c_char_p))]


class Descriptor(C.Structure):
    _fields_ = [(n, C.c_char_p) for n in ('name', 'title', 'desc')] + [
        (n, C.c_int) for n in ('type', 'unit', 'size', 'cap', 'constraint_type')] + [('constraint', Constraint)]


class Parameters(C.Structure):
    _fields_ = [(n, C.c_int) for n in ('format', 'last_frame', 'bytes_per_line', 'pixels_per_line', 'lines', 'depth')]


class Device(C.Structure):
    _fields_ = [(n, C.c_char_p) for n in ('name', 'vendor', 'model', 'type')]


class Sane:
    """Small typed binding; no direct USB or private backend entry points."""
    def __init__(self, library='libsane.so.1'):
        self.lib = C.CDLL(library)
        self.handle = C.c_void_p()
        ptr = C.c_void_p
        ip = C.POINTER(C.c_int)
        dp = C.POINTER(C.POINTER(Device))
        signatures = {
            'init': (C.c_int, [ip, ptr]), 'exit': (None, []),
            'get_devices': (C.c_int, [C.POINTER(dp), C.c_int]),
            'open': (C.c_int, [C.c_char_p, C.POINTER(ptr)]), 'close': (None, [ptr]),
            'get_option_descriptor': (C.POINTER(Descriptor), [ptr, C.c_int]),
            'control_option': (C.c_int, [ptr, C.c_int, C.c_int, ptr, ip]),
            'get_parameters': (C.c_int, [ptr, C.POINTER(Parameters)]),
            'start': (C.c_int, [ptr]), 'read': (C.c_int, [ptr, ptr, C.c_int, ip]),
            'cancel': (None, [ptr]), 'set_io_mode': (C.c_int, [ptr, C.c_int]),
            'strstatus': (C.c_char_p, [C.c_int]),
        }
        for name, (result, args) in signatures.items():
            fn = getattr(self.lib, 'sane_' + name)
            fn.restype, fn.argtypes = result, args
        self.check(self.lib.sane_init(None, None), 'init')

    def check(self, status, operation):
        if status != GOOD:
            message = self.lib.sane_strstatus(status) or b'unknown'
            raise Failure(f'{operation}: SANE {status} ({message.decode(errors="replace")})')

    def open(self):
        devices = C.POINTER(C.POINTER(Device))()
        self.check(self.lib.sane_get_devices(C.byref(devices), 1), 'get_devices')
        found = []
        i = 0
        while devices[i]:
            d = devices[i].contents
            if d.name in (b'opticbook4800', b'opticbook4800:opticbook4800'):
                found.append((d.name, d.model))
            i += 1
        require(len(found) == 1 and found[0][1] == b'OpticBook 4800', 'Expected exactly one real OpticBook 4800 (simulation refused)')
        self.check(self.lib.sane_open(found[0][0], C.byref(self.handle)), 'open')
        _, d = self.option('resolution')
        require(d.type == TYPE_INT and d.constraint_type == CONSTRAINT_RANGE and
                (d.constraint.range.contents.min, d.constraint.range.contents.max, d.constraint.range.contents.quant) == (100, 1200, 1),
                'Unexpected resolution range')

    def close(self):
        if self.handle:
            self.lib.sane_close(self.handle)  # Joins the backend worker; never kill it.
            self.handle = C.c_void_p()

    def shutdown(self):
        self.close()
        self.lib.sane_exit()

    def option(self, name):
        for i in range(1, 256):
            d = self.lib.sane_get_option_descriptor(self.handle, i)
            if not d:
                break
            if d.contents.name == name.encode():
                return i, d.contents
        raise Failure(f'Missing option {name}')

    def set(self, name, value):
        i, d = self.option(name)
        require(d.cap & CAP_SOFT_SELECT and not d.cap & CAP_INACTIVE, f'Inactive/non-settable option {name}')
        if isinstance(value, str):
            require(d.type == TYPE_STRING and len(value.encode()) < d.size <= 4096, f'Unexpected string option {name}')
            data = C.create_string_buffer(value.encode(), d.size)
        else:
            require(d.type in (TYPE_BOOL, TYPE_INT, TYPE_FIXED) and d.size == 4, f'Unexpected word option {name}')
            data = C.c_int(value)
        flags = C.c_int()
        self.check(self.lib.sane_control_option(self.handle, i, ACTION_SET, C.byref(data), C.byref(flags)), name)
        require(not flags.value & INFO_INEXACT, f'Inexact option {name}')
        # Descriptors may change after mode selection; never cache their indices.
        i, readback = self.option(name)
        require(readback.size == C.sizeof(data), f'Option size changed for {name}')
        self.check(self.lib.sane_control_option(self.handle, i, ACTION_GET, C.byref(data), None), 'readback ' + name)
        actual = data.value.decode() if isinstance(value, str) else data.value
        require(actual == value, f'Option {name}: wanted {value}, got {actual}')

    def configure(self, step):
        self.set('mode', step.mode)
        self.set('resolution', step.dpi)
        self.set('preview', 0)
        self.set('tl-x', 0)
        self.set('tl-y', 0)
        require(not step.gray_reference or step.crop_px, 'Missing mixed-tone crop')
        for index, name in enumerate(('br-x', 'br-y')):
            _, d = self.option(name)
            require(d.type == TYPE_FIXED and d.constraint_type == CONSTRAINT_RANGE, f'Invalid geometry option {name}')
            self.set(name, pixel_to_fixed(step.crop_px[index + 2], step.dpi) if step.crop_px
                     else d.constraint.range.contents.max)
        if step.crop_px:
            for index, name in enumerate(('tl-x', 'tl-y')):
                self.set(name, pixel_to_fixed(step.crop_px[index], step.dpi))
        if step.depth == 1:
            self.set('threshold', BW_THRESHOLD)
        return self.parameters()

    def parameters(self):
        p = Parameters()
        self.check(self.lib.sane_get_parameters(self.handle, C.byref(p)), 'parameters')
        return tuple(getattr(p, n) for n, _ in Parameters._fields_)

    def start(self):
        self.check(self.lib.sane_start(self.handle), 'start (never retried)')

    def nonblocking(self):
        self.check(self.lib.sane_set_io_mode(self.handle, 1), 'nonblocking read')

    def cancel(self):
        self.lib.sane_cancel(self.handle)

    def read(self, buffer):
        got = C.c_int()
        status = self.lib.sane_read(self.handle, buffer, len(buffer), C.byref(got))
        require(0 <= got.value <= len(buffer), 'Invalid SANE read count')
        require(status == GOOD or got.value == 0, 'Unexpected data on non-GOOD status')
        return status, C.string_at(buffer, got.value) if got.value else b''


def expected_parameters(step):
    return (FRAME_RGB if step.mode == 'Color' else FRAME_GRAY, 1, step.stride, step.width, step.height, step.depth)


# Backend log line formats (sane/backend/opticbook4800/opticbook4800_log.h):
#   console   "opticbook4800: LEVEL component: text"
#   scanner.log  "<timestamp> <pid> LEVEL component: text"
CONSOLE_LINE = re.compile(r'opticbook4800: (ERROR|WARN|INFO|DEBUG) ([a-z0-9]+): (.*)')
FILE_LINE = re.compile(r'\S+ \d+ (ERROR|WARN|INFO|DEBUG) ([a-z0-9]+): (.*)')


def console_text(line, component):
    """Text of a console line of the given component, else None."""
    m = CONSOLE_LINE.fullmatch(line)
    return m.group(3) if m and m.group(2) == component else None


def session_events(lines, pattern):
    """Session event names, in order, from console or scanner.log lines."""
    events = []
    for line in lines:
        m = pattern.fullmatch(line)
        if m and m.group(2) == 'session':
            events.append(m.group(3))
    return events


class Tail:
    """Per-request native diagnostic stream; consume complete lines only."""
    def __init__(self, path):
        self.path = path
        st = path.stat()
        self.identity = (st.st_dev, st.st_ino)
        self.offset = st.st_size
        self.pending = b''
        self.lines = []
        self.times = {}

    def poll(self, start):
        with self.path.open('rb') as f:
            st = os.fstat(f.fileno())
            require((st.st_dev, st.st_ino) == self.identity and f.seek(0, 2) >= self.offset, 'Frontend log replaced or truncated')
            f.seek(self.offset)
            data = f.read()
            self.offset = f.tell()
        parts = (self.pending + data).split(b'\n')
        self.pending = parts.pop()
        for raw in parts:
            line = raw.decode(errors='replace').strip()
            self.lines.append(line)
            event = console_text(line, 'session')
            if event is not None:
                self.times.setdefault(event, round(time.monotonic() - start, 4))

    @property
    def events(self):
        return session_events(self.lines, CONSOLE_LINE)

    @property
    def anomalies(self):
        """Backend warnings and errors, other than ordinary session transitions."""
        found = []
        for line in self.lines:
            m = CONSOLE_LINE.fullmatch(line)
            if m and m.group(1) in ('WARN', 'ERROR') and m.group(2) != 'session':
                found.append(line)
        return found

    @property
    def summary(self):
        matches = [re.fullmatch(r'Image acquisition (?:complete: (\d+) bytes|'
                                r'(?:interrupted|incomplete) after (\d+) bytes)',
                                console_text(line, 'scan') or '') for line in self.lines]
        values = [int(m.group(1) or m.group(2)) for m in matches if m]
        require(len(values) <= 1, 'Multiple acquisition summaries')
        return values[0] if values else None


class Journal:
    """Read-only snapshot. Rotation happens at scan admission, before events.

    Correlate the entire appended sequence to this process's session lines,
    rather than assuming a terminal string anywhere in the file is current.
    """
    def __init__(self, path):
        self.path = path
        self.identity, self.offset = self.snapshot(path)

    @staticmethod
    def snapshot(path):
        try:
            st = path.stat()
            return (st.st_dev, st.st_ino), st.st_size
        except FileNotFoundError:
            return None, 0

    def appended(self):
        identity, size = self.snapshot(self.path)
        require(identity is not None, 'Persistent journal missing')
        if self.identity is None:
            offset = 0
        elif identity == self.identity:
            require(size >= self.offset, 'Journal truncated')
            offset = self.offset
        else:
            old = self.path.with_name(self.path.name + '.1')
            require(self.snapshot(old) == (self.identity, self.offset), 'Unrecognized journal rotation/concurrent append')
            offset = 0
        with self.path.open('rb') as f:
            st = os.fstat(f.fileno())
            require((st.st_dev, st.st_ino) == identity, 'Journal replaced during read')
            f.seek(offset)
            data = f.read()
        require(data.endswith(b'\n'), 'Journal incomplete or empty')
        return session_events(data.decode('ascii').splitlines(), FILE_LINE)


def observed_calibration(tail):
    cache = sum((console_text(line, 'scan') or '').startswith('Calibration: reused')
                for line in tail.lines)
    cal = [e for e in tail.events if e.startswith('CAL_') and e != 'CAL_FEED_SENT']
    return 'cache' if cache == 1 and not cal else 'fresh' if cache == 0 and cal == CAL_EVENTS else 'unknown'


def validate_evidence(tail, journal, step, expected_cal, terminal, cold=False):
    events = tail.events
    require(events == journal.appended(), 'Persistent journal and current process events differ')
    require(events.count('BEGIN_SCAN') == 1 and events.count('SESSION_POWERED') == 1, 'Missing or duplicate acquisition admission')
    require(events.count('MAIN_SCAN_SENT') == 1 and events.count('HOME_IDLE_OBSERVED') == 1 and events[-1] == terminal,
            'Missing, duplicate or out-of-order terminal evidence')
    require(events.index('MAIN_SCAN_SENT') < events.index('HOME_IDLE_OBSERVED') < len(events)-1,
            'Invalid HOME sequence')
    require(not any(e in events for e in ('UNCERTAIN', 'POSITION_UNVERIFIED', 'RECOVERY_POWER', 'RECOVERY_HOMED')), 'Uncertain or unplanned recovery')
    require([t for t in map(lambda l: console_text(l, 'scan'), tail.lines)
             if t and t.startswith('Backend revision: ')] == ['Backend revision: ' + REVISION],
            'Unexpected runtime revision')
    if cold:
        require(events.count('E1_APPLY') == 1 and events.count('E1_READY') == 1 and
                events.index('E1_APPLY') < events.index('E1_READY') < events.index('MAIN_SCAN_SENT'),
                'Cold electrical baseline not confirmed by backend E1 events')
    actual = observed_calibration(tail)
    require(actual == expected_cal, f'Calibration expected {expected_cal}, observed {actual}')
    if actual == 'fresh':
        require(all(events.index(e) < events.index('MAIN_SCAN_SENT') for e in CAL_EVENTS), 'Calibration events not before main acquisition')
    # Any warning or error line (clamped AFE, main-start readback difference,
    # unavailable scanner.log, failed acquisition...) fails the request.
    require(not tail.anomalies, 'Backend reported a diagnostic anomaly: ' + '; '.join(tail.anomalies[:3]))
    require(terminal in ('SCAN_RESTED', 'CANCEL_RESTED'), 'Unexpected terminal')
    if terminal == 'SCAN_RESTED':
        require(events.count('IMAGE_COMPLETE') == 1 and events.index('MAIN_SCAN_SENT') < events.index('IMAGE_COMPLETE') < events.index('HOME_IDLE_OBSERVED') and tail.summary == step.usb,
                'Complete acquisition USB count or image event mismatch')
    else:
        cancel_events = ['MAIN_SCAN_SENT', 'CANCEL_REQUESTED', 'IMAGE_INTERRUPTED', 'CANCEL_RETURNING_HOME', 'HOME_IDLE_OBSERVED', 'CANCEL_RESTED']
        require('IMAGE_COMPLETE' not in events and [e for e in events if e in cancel_events] == cancel_events and tail.summary is not None and 0 < tail.summary < step.usb,
                'Cancellation did not complete during the main image')
    return actual


def pnm_header(step):
    magic = 'P4' if step.depth == 1 else 'P6' if step.mode == 'Color' else 'P5'
    return f'{magic}\n{step.width} {step.height}\n'.encode() + (b'' if step.depth == 1 else b'255\n')


def pixel_to_fixed(pixel, dpi):
    """Nearest SANE 16.16 millimetre coordinate of a pixel edge."""
    return (pixel * 254 * 65536 + dpi * 5) // (dpi * 10)


def read_pnm(path, step):
    """Read only the exact PNM format emitted by this validator."""
    data = path.read_bytes()
    header = pnm_header(step)
    require(data.startswith(header) and len(data) == len(header) + step.stride * step.height,
            f'Invalid reference/output image: {path}')
    return data[len(header):]


def compare_partial_geometry(step, reference, reference_path, part_path):
    """Small integer shift search on a fixed textured target (green channel).

    The search is in full-page coordinates; sampling is independent of the
    backend's CCD/motion model. A textureless reference is inconclusive.
    """
    page, part = read_pnm(reference_path, reference), read_pnm(part_path, step)
    require(step.mode == reference.mode == 'Color' and step.dpi == reference.dpi,
            'Geometry comparison requires matching RGB DPI')
    x0, y0, _, _ = step.crop_px
    limit = 6 if step.dpi == 300 else 10
    points = [(x, y) for y in range(limit, step.height-limit, max(1, step.height//100))
              for x in range(limit, step.width-limit, max(1, step.width//100))]
    values = [part[(y*step.width+x)*3+1] for x,y in points]
    n = len(values)
    total = sum(values)
    variance = sum(v*v for v in values) - total*total/n
    require(n > 100 and variance/n >= 25, 'Geometry target has insufficient texture; comparison inconclusive')
    scores = {}
    for dy in range(-limit, limit+1):
        for dx in range(-limit, limit+1):
            other = [page[((y0+y+dy)*reference.width+x0+x+dx)*3+1] for x,y in points]
            s = sum(other)
            var = sum(v*v for v in other)-s*s/n
            scores[dx,dy] = ((sum(a*b for a,b in zip(values,other))-total*s/n) /
                              math.sqrt(variance*var)) if var > 0 else -1
    # Prefer the smallest shift at an exactly equal score.
    dx,dy = max(scores,key=lambda p:(scores[p],-abs(p[0])-abs(p[1])))
    peak = scores[dx,dy]
    def refine(a,b):
        # Parabolic estimate near the integer correlation peak; diagnostic
        # only (the pass bound uses reproducible integer shifts).
        if a not in scores or b not in scores:
            return 0.
        left, right = scores[a], scores[b]
        curvature = left+right-2*peak
        return max(-.5,min(.5,(left-right)/(2*curvature))) if curvature < 0 else 0.
    passed = peak >= .85 and abs(dx) <= (1 if step.dpi==300 else 2) and abs(dy) <= (2 if step.dpi==300 else 3)
    return dict(passed=passed, dx_pixels=dx, dy_pixels=dy,
                dx_estimate=round(dx+refine((dx-1,dy),(dx+1,dy)),3),
                dy_estimate=round(dy+refine((dx,dy-1),(dx,dy+1)),3),
                correlation=round(peak,5), samples=n)


def compare_partial_shading(step, reference, reference_path, part_path):
    """Column residuals, local indexing and 42-column periodicity on a uniform target."""
    page, part = read_pnm(reference_path, reference), read_pnm(part_path, step)
    x0, y0, _, _ = step.crop_px
    require(step.dpi == reference.dpi == 300 and step.mode == reference.mode == 'Color',
            'Shading comparison requires common 300 dpi RGB')
    results = []
    for c in range(3):
        residual = []
        for x in range(step.width):
            samples = [part[(y*step.width+x)*3+c]-
                       page[((y0+y)*reference.width+x0+x)*3+c] for y in range(10,step.height-10)]
            residual.append(sum(samples)/len(samples))
        phases = [sum(residual[p::42])/len(residual[p::42]) for p in range(42)]
        mean = sum(residual)/len(residual)
        p95 = sorted(map(abs,residual))[int(.95*(len(residual)-1))]
        amplitude = max(phases)-min(phases)
        # Remove slow illumination trends; a one-column shading misalignment
        # can leave a small but abrupt fixed-pattern residual.
        highpass = []
        for x in range(len(residual)):
            local = residual[max(0,x-7):x+8]
            highpass.append(abs(residual[x]-sum(local)/len(local)))
        highpass_p95 = sorted(highpass)[int(.95*(len(highpass)-1))]
        results.append(dict(mean=round(mean,3), p95_abs=round(p95,3), phase_range=round(amplitude,3),
                            highpass_p95=round(highpass_p95,3),
                            passed=abs(mean)<=5 and p95<=8 and amplitude<=3 and highpass_p95<=2))
    return dict(passed=all(c['passed'] for c in results),channels=results)


def select_threshold_crop(step, gray_step, path):
    """Find a deterministic mixed-tone window with stable samples of both classes.

    Search overlapping windows, maximizing the smaller stable class. The margin
    avoids choosing a region consisting chiefly of pixels near the threshold.
    The image is a host-side reference; the USB acquisition is unchanged.
    """
    require(gray_step.mode == 'Gray' and gray_step.dpi == step.dpi,
            'Threshold reference must be full gray at the same resolution')
    gray = read_pnm(path, gray_step)
    # Classify once; bytes.count runs in C on each short row slice.
    classes = gray.translate(bytes(1 if i < BW_THRESHOLD - BW_MARGIN else
                                   2 if i >= BW_THRESHOLD + BW_MARGIN else 0
                                   for i in range(256)))
    minimum = (step.width * step.height * BW_MIN_CLASS_PERCENT + 99) // 100
    def origins(limit, size):
        require(limit >= size, 'Threshold crop exceeds reference')
        return sorted(set(range(0, limit - size + 1, max(1, size // 2))) | {limit - size})
    best = None
    best_score = minimum - 1
    for y in origins(gray_step.height, step.height):
        require(not STOP, 'Interrupted while selecting threshold crop')
        for x in origins(gray_step.width, step.width):
            rows = [classes[i * gray_step.width + x:i * gray_step.width + x + step.width]
                    for i in range(y, y + step.height)]
            score = min(sum(row.count(1) for row in rows),
                        sum(row.count(2) for row in rows))
            if score > best_score:
                best_score = score
                best = (x, y, x + step.width, y + step.height)
    require(best is not None,
            'No mixed-tone threshold crop found in gray reference; use a dark/light text target')
    return replace(step, crop_px=best)


def compare_threshold_crop(step, gray_step, gray_path, bw_path):
    """Compare independent acquisitions; allow bounded variation away from threshold."""
    gray = read_pnm(gray_path, gray_step)
    bw = read_pnm(bw_path, step)
    check_padding(step, bw, 0)
    x0, y0, x1, y1 = step.crop_px
    require(0 <= x0 < x1 <= gray_step.width and 0 <= y0 < y1 <= gray_step.height
            and x1 - x0 == step.width and y1 - y0 == step.height,
            'Invalid threshold comparison rectangle')
    stable_black = stable_white = black_errors = white_errors = mismatch = 0
    for y in range(step.height):
        for x in range(step.width):
            sample = gray[(y0 + y) * gray_step.width + x0 + x]
            black = bool(bw[y * step.stride + x // 8] & (0x80 >> (x % 8)))
            mismatch += black != (sample < BW_THRESHOLD)
            if sample < BW_THRESHOLD - BW_MARGIN:
                stable_black += 1
                black_errors += not black
            elif sample >= BW_THRESHOLD + BW_MARGIN:
                stable_white += 1
                white_errors += black
    total = step.width * step.height
    passed = (100 * min(stable_black, stable_white) >= BW_MIN_CLASS_PERCENT * total
              and 100 * black_errors <= BW_MAX_STABLE_ERROR_PERCENT * stable_black
              and 100 * white_errors <= BW_MAX_STABLE_ERROR_PERCENT * stable_white)
    return dict(passed=passed, threshold=BW_THRESHOLD, margin=BW_MARGIN,
                pixels=total, mismatches=mismatch, stable_black=stable_black,
                stable_white=stable_white, stable_black_errors=black_errors,
                stable_white_errors=white_errors)


def check_padding(step, data, offset):
    if step.depth == 1 and step.width % 8:
        mask = (1 << (8 - step.width % 8)) - 1
        first = (step.stride - 1 - offset) % step.stride
        require(all(not b & mask for b in data[first::step.stride]), 'Non-white B&W padding bits')


def acquire(sane, step, expected_cal, directory, log, journal_path, result,
            cold=False, campaign_origin=None):
    """One request, one cancel maximum. No SANE call from another thread."""
    before = sane.configure(step)
    result['parameters_before'] = before
    require(before == expected_parameters(step), f'Unexpected pre-start parameters {before}')
    require(not STOP, 'Interrupted before start')
    tail, journal = Tail(log), Journal(journal_path)
    part = directory / (step.stem + '.partial')
    final = directory / (step.stem + {1: '.pbm', 8: '.ppm' if step.mode == 'Color' else '.pgm'}[step.depth])
    count, issued, status, started, terminal = 0, False, None, False, None
    start = time.monotonic()
    result['request_time'] = now()
    result['log_offset_start'] = tail.offset
    times = result['seconds'] = {}
    buffer = C.create_string_buffer(1024 * 1024)
    try:
        with part.open('xb') as f:
            f.write(pnm_header(step))
            require(not STOP, 'Interrupted before start')
            start = time.monotonic()
            result['request_time'] = now()
            if campaign_origin is not None:
                result['campaign_offset'] = round(start - campaign_origin, 4)
            sane.start()
            started = True
            sane.nonblocking()
            times['start_return'] = round(time.monotonic() - start, 4)
            after = sane.parameters()
            result['parameters_after'] = after
            require(after == before, 'SANE parameters changed after start')
            rest_since = None
            while True:
                tail.poll(start)
                events = tail.events
                require('UNCERTAIN' not in events and 'POSITION_UNVERIFIED' not in events,
                        'Backend reported uncertain position')
                require(not any('hardware completion failed' in line or
                                'acquisition failed:' in line or
                                re.search(r'scan: Result (?!GOOD|CANCELLED)', line)
                                for line in tail.lines),
                        'Backend reported an acquisition failure')
                require(time.monotonic() - start < SCAN_DEADLINE,
                        'Watchdog: acquisition not completed')
                planned_cancel = (step.cancel and step.cancel_at in events
                                  and 'IMAGE_COMPLETE' not in events)
                if not issued and status is None and (STOP or planned_cancel):
                    sane.cancel()
                    issued = True
                    times['cancel_requested'] = round(time.monotonic() - start, 4)
                if status is None:
                    code, data = sane.read(buffer)
                    if code == GOOD:
                        if data:
                            times.setdefault('first_sane_byte', round(time.monotonic() - start, 4))
                            times['last_sane_byte'] = round(time.monotonic() - start, 4)
                            require(count + len(data) <= step.stride * step.height, 'SANE frame exceeds expected size')
                            check_padding(step, data, count)
                            f.write(data)
                            count += len(data)
                            continue
                    elif code in (EOF, CANCELLED):
                        status = code
                        times['sane_end'] = round(time.monotonic() - start, 4)
                        rest_since = time.monotonic()
                    else:
                        status = code
                        sane.check(code, 'read')
                terminal = next((e for e in reversed(events) if e in ('SCAN_RESTED', 'CANCEL_RESTED')), None)
                # The summary follows return. Cancel completion message follows USB/lock release.
                released_cancel = any('acquisition cancelled; scanner released' in s for s in tail.lines)
                # Early user cancellation may precede both main acquisition and
                # its summary. Report the actual worker closure, never a pass.
                if (STOP and issued and status == CANCELLED and released_cancel
                        and (not events or events[-1] in ('LOCK_RESTED', 'ABORTED_PREPOWER'))):
                    terminal = events[-1] if events else None
                    if events:
                        require(events == journal.appended(),
                                'Persistent journal and current process events differ')
                    else:
                        require(journal.snapshot(journal.path) ==
                                (journal.identity, journal.offset),
                                'Journal changed during pre-admission cancellation')
                    raise Failure('User interrupted before main acquisition; worker stopped safely')
                # Fresh calibration prints its AFE result after the summary.
                # Wait for that complete line so a clamped result cannot escape.
                afe_ready = (observed_calibration(tail) != 'fresh' or
                             any((console_text(line, 'scan') or '').startswith('Calibration: performed')
                                 for line in tail.lines))
                if (status is not None and terminal and tail.summary is not None and afe_ready
                        and (terminal != 'CANCEL_RESTED' or released_cancel)):
                    break
                require(time.monotonic() - start < SCAN_DEADLINE and
                        (rest_since is None or time.monotonic() - rest_since < REST_DEADLINE),
                        'Watchdog: acquisition or verified rest not observed')
                time.sleep(POLL)
        result.update(sane_bytes=count, sane_status=status, cancel_requested=issued,
                      terminal=terminal or next((e for e in reversed(tail.events) if e in ('SCAN_RESTED', 'CANCEL_RESTED', 'UNCERTAIN')), None), usb_main_bytes_reported=tail.summary)
        result['calibration_observed'] = observed_calibration(tail)
        validate_evidence(tail, journal, step, expected_cal, terminal, cold)
        result['cold_e1_confirmed'] = cold if cold else None
        result['verified_rest'] = True
        require(not STOP, 'User interrupted campaign; no new acquisition')
        if status == EOF and terminal == 'SCAN_RESTED':
            require(count == step.stride * step.height, 'Truncated SANE frame')
            part.rename(final)
            result['image'] = final.name
            require(not step.cancel, 'Planned cancellation arrived too late; complete image retained')
            result['status'] = 'PENDING_VISUAL'
        else:
            require(step.cancel and issued and status == CANCELLED and terminal == 'CANCEL_RESTED',
                    'Unexpected cancellation or incomplete transfer')
            part.unlink()
            result['status'] = 'PENDING_VISUAL'
    except BaseException:
        # Errors never authorize a second request. Do not cancel again or cancel
        # a finished frame; close joins the backend's normal safe return path.
        if started and not issued and status is None and 'UNCERTAIN' not in tail.events and 'POSITION_UNVERIFIED' not in tail.events:
            sane.cancel()
            issued = True
        raise
    finally:
        try:
            result['usb_main_bytes_reported'] = tail.summary
        except Failure:
            result['usb_main_bytes_reported'] = None
        result.update(sane_bytes=count, sane_status=status, cancel_requested=issued,
                      terminal=terminal or next((e for e in reversed(tail.events) if e in ('SCAN_RESTED', 'CANCEL_RESTED', 'UNCERTAIN')), None), log_offset_end=tail.offset, event_seconds=tail.times, events=tail.events,
                      calibration_observed=observed_calibration(tail),
                      partial_file=part.name if part.exists() else None)


def loaded_backend():
    paths = set()
    for line in Path('/proc/self/maps').read_text().splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) == 6 and '/libsane-opticbook4800.so' in fields[5]:
            paths.add(Path(fields[5]))
    require(len(paths) == 1, 'Cannot identify a single loaded backend library')
    path = paths.pop()
    require(path.is_file() and REVISION.encode() in path.read_bytes(), 'Loaded backend does not contain required revision')
    require(str(path).startswith(('/usr/lib/', '/usr/lib64/', '/usr/local/lib/')), 'Nonstandard backend location refused')
    return str(path)


def write_report(directory, report):
    tmp = directory / 'report.json.tmp'
    tmp.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(directory / 'report.json')
    lines = ['# OpticBook 4800 validation', '', f"Started: {report['started']}", f"Driver: {report.get('driver', 'not verified')}",
             f"Revision: {report.get('driver_revision', 'not verified')}", f"Commit: {report.get('commit', 'unknown')}",
             f"Scenario: {report['scenario']}", f"Outcome: {report['outcome']}", '',
             '| No. | DPI/mode | Result | Dimensions expected / observed | Calibration expected / observed | SANE bytes expected / observed | Main USB bytes reference / reported | Terminal | Image |',
             '|---:|---|---|---|---|---|---|---|---|']
    for row in report['steps']:
        p = row.get('parameters_after') or row.get('parameters_before')
        geometry = f'{p[3]}×{p[4]}' if p else '—'
        expected = f"{row['expected_width']}×{row['expected_height']}"
        lines.append(f"| {row['number']} | {row['dpi']} {row['mode']} | {row['status']} | {expected} / {geometry} | {row['expected_calibration']} / {row.get('calibration_observed','—')} | {row['expected_sane_bytes'] if row['expected_sane_bytes'] is not None else 'variable'} / {row.get('sane_bytes','—')} | {row['expected_usb_bytes']} / {row.get('usb_main_bytes_reported','—')} | {row.get('terminal','—')} | {row.get('image','—')} |")
    lines += ['', '## Observed elapsed seconds from request (not USB timestamps)', '',
              '| No. | Clock origin | campaign offset | next-start delay | start return | MAIN_SCAN_SENT | IMAGE_COMPLETE | first SANE byte | last SANE byte | SANE end | HOME_IDLE_OBSERVED | terminal |',
              '|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for row in report['steps']:
        if 'seconds' not in row:
            continue
        t, e = row['seconds'], row.get('event_seconds', {})
        values = [row.get('campaign_offset'), row.get('next_start_delay'),
                  t.get('start_return'), e.get('MAIN_SCAN_SENT'), e.get('IMAGE_COMPLETE'),
                  t.get('first_sane_byte'), t.get('last_sane_byte'), t.get('sane_end'),
                  e.get('HOME_IDLE_OBSERVED'), e.get(row.get('terminal'))]
        lines.append('| ' + ' | '.join([str(row['number']),
                                     row.get('timing_invocation', '—'),
                                     *[str(x) if x is not None else '—' for x in values]]) + ' |')
    lines += ['', '## Human observations and capture references', '']
    for item in report['observations']:
        lines.append(f"- Before {item['before']}: {item['type']} — {item['note'] or 'confirmed'}")
    for item in report['captures']:
        lines.append(f"- USB capture: {item.get('path', 'explicitly disabled')}")
    for row in report['steps']:
        if 'partial_comparison' in row:
            lines.append(f"\u002d Step {row['number']}: partial comparison {row['partial_comparison']}.")
        if 'threshold_check' in row:
            check = row['threshold_check']
            lines.append(f"- Step {row['number']}: threshold check {check['passed']}; crop {row['crop_px']}; "
                         f"{check['mismatches']}/{check['pixels']} mismatches; stable black/white errors "
                         f"{check['stable_black_errors']}/{check['stable_black']}, "
                         f"{check['stable_white_errors']}/{check['stable_white']}.")
        if 'error' in row:
            lines.append(f"- Step {row['number']}: {row['error']}")
    lines += ['', f"Frontend log: {report['frontend_log']}; diagnostic source: {report['journal_source']}.",
              f"Capture may still be running: {report.get('capture_may_still_be_running', 'not yet known')}.",
              'See report.json for parameters, detailed monotonic timings, event sequences and prior report references.',
              'USB values are driver-reported main image payload; exact USB times and cancellation suffix bytes require offline PCAP analysis.',
              'PENDING_VISUAL is not a physical pass. Partial files are never valid images.',
              'Physical watchpoint: ' + report.get('physical_watchpoint', 'not recorded') + '.']
    tmp = directory / 'report.md.tmp'
    tmp.write_text('\n'.join(lines) + '\n')
    tmp.replace(directory / 'report.md')


def capture_command(*args):
    subprocess.run(['sudo', str(ROOT / 'tools/usbmon_capture.sh'), *map(str, args)], check=True)


def usb_identity():
    """Check Linux USB node permissions via sysfs only, without opening it."""
    matches = []
    for entry in Path('/sys/bus/usb/devices').iterdir():
        try:
            if ((entry / 'idVendor').read_text().strip(), (entry / 'idProduct').read_text().strip()) == ('07b3', '1301'):
                matches.append((int((entry / 'busnum').read_text()), int((entry / 'devnum').read_text())))
        except FileNotFoundError:
            continue  # USB interfaces and unrelated disappearing devices.
    require(len(matches) == 1, 'Expected exactly one USB 07b3:1301 device')
    bus, device = matches[0]
    node = Path(f'/dev/bus/usb/{bus:03d}/{device:03d}')
    require(os.access(node, os.R_OK | os.W_OK), f'No ordinary-user read/write permission on {node}')
    return {'bus': bus, 'device': device, 'node': str(node)}


def preflight(directory, console):
    require(os.geteuid() != 0, 'Run as the ordinary scanner user, not root')
    # An isolated campaign must not compete with another scanner consumer.
    for process in ('xsane', 'scanimage', 'simple-scan', 'skanlite', 'scanbd'):
        p = subprocess.run(['pgrep', '-x', process], capture_output=True)
        require(p.returncode == 1, f'Close {process} or check pgrep before running')
    require(grp.getgrnam('opticbook4800').gr_gid in [os.getegid(), *os.getgroups()], 'Missing opticbook4800 group')
    require(os.access(JOURNAL.parent, os.R_OK | os.X_OK), 'Cannot access journal directory')
    identity = usb_identity()
    # Guard against an installation not yet migrated, or an external poller.
    for service in ('opticbook4800-buttons.service', 'scanbd.service'):
        state = subprocess.run(['systemctl', 'is-active', service], capture_output=True, text=True)
        require(state.stdout.strip() in ('inactive', 'failed', 'unknown'), f'Stop {service} or verify systemctl availability')
    disk_gib = 2 if REVISION == PARTIAL_REVISION else 6
    ram_gib = 1 if REVISION == PARTIAL_REVISION else 2
    require(shutil.disk_usage(directory).free >= disk_gib * 1024**3,
            f'Need at least {disk_gib} GiB free on output filesystem')
    memory = re.search(r'^MemAvailable:\s+(\d+)', Path('/proc/meminfo').read_text(), re.M)
    require(memory and int(memory.group(1)) >= ram_gib * 1024**2, f'Need {ram_gib} GiB available RAM')
    mount = subprocess.run(['findmnt', '-n', '-o', 'TARGET,SOURCE,FSTYPE', '-T', str(directory)], capture_output=True, text=True, check=True).stdout.strip()
    print(f'Output: {directory}; mount: {mount}', file=console)
    if JOURNAL.exists():
        last = session_events(JOURNAL.read_text().splitlines(), FILE_LINE)
        require(not last or last[-1] in ('SCAN_RESTED', 'CANCEL_RESTED', 'LOCK_RESTED', 'RECOVERY_HOMED', 'ABORTED_PREPOWER', 'HOME_COLD_OBSERVED'),
                'Previous journal terminal not rested; follow the recovery procedure in docs/HARDWARE.md before any campaign')
    return {'mount': mount, 'usb': identity}


def campaign(args, directory, console):
    global STOP
    campaign_origin = time.monotonic()
    prior_local = None
    log = directory / 'frontend.log'
    report = {'scenario': args.campaign, 'started': now(), 'expected_revision': REVISION, 'outcome': 'IN_PROGRESS',
              'captures': [], 'observations': [], 'steps': [], 'frontend_log': 'frontend.log',
              'journal_source': str(JOURNAL), 'timing_clock': 'monotonic; session events observed by frontend polling',
              'physical_watchpoint': ('Partial motion, shading and image geometry require physical validation'
                                      if args.campaign=='partial-platen' else
                                      'Immediate restart physically exercised on 28 November 2026'),
              'timing_invocation': directory.name,
              'validator_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    for s in STEPS:
        report['steps'].append(dict(number=s.number, dpi=s.dpi, mode=s.mode, cancel=s.cancel, expected_calibration=s.calibration,
                                    expected_width=s.width, expected_height=s.height, expected_sane_bytes=None if s.cancel else s.stride*s.height,
                                    expected_usb_bytes=s.usb, status='NOT_RUN'))
        if s.crop_px:
            report['steps'][-1]['crop_px'] = s.crop_px
        if s.cancel:
            report['steps'][-1]['cancel_at'] = s.cancel_at
    sane = None
    capturing = False
    current = None
    safe_stop = True
    segment = None
    try:
        report['commit'] = subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip() or 'unknown'
        write_report(directory, report)
        report['initial_environment'] = preflight(directory, console)
        if args.previous_report:
            previous = json.loads(Path(args.previous_report).read_text())
            require(previous.get('scenario') == args.campaign and previous.get('expected_revision') == REVISION and previous.get('driver_revision') == REVISION,
                    'Previous report scenario/revision mismatch')
            for row in previous['steps']:
                n = row['number']
                if 1 <= n < args.start and row['status'] == 'PASS':
                    reference = report['steps'][n-1]
                    require(all(row.get(k) == reference[k] for k in ('dpi','mode','expected_width','expected_height','expected_usb_bytes','cancel')), 'Prior report step mismatch')
                    if STEPS[n-1].gray_reference:
                        require(row.get('threshold_check', {}).get('passed') is True,
                                'Previous report lacks mixed-tone threshold proof; resume at the threshold step')
                    if STEPS[n-1].geometry_reference or STEPS[n-1].white_reference:
                        require(row.get('partial_comparison', {}).get('passed') is True,
                                'Previous report lacks partial comparison proof')
                        require(tuple(row.get('crop_px', ())) == STEPS[n-1].crop_px,
                                'Previous partial rectangle changed')
                    report['steps'][n-1] = dict(row, prior_report=row.get('prior_report', str(Path(args.previous_report).resolve())))
        missing = next((row['number'] for row in report['steps'][:args.start-1]
                        if row['status'] != 'PASS'), None)
        require(missing is None,
                f'Resume requires previous passing report without gaps; start at --from {missing}')
        # Explicit, noninteractive SANE configuration enables only the intended backend.
        conf = directory / 'sane-config'
        conf.mkdir()
        (conf / 'dll.conf').write_text('opticbook4800\n')
        os.environ['SANE_CONFIG_DIR'] = str(conf)
        sane = Sane()
        sane.open()
        report['driver'] = loaded_backend()
        report['driver_revision'] = REVISION
        report['driver_sha256'] = hashlib.sha256(Path(report['driver']).read_bytes()).hexdigest()
        if args.previous_report:
            require(previous.get('driver_sha256') == report['driver_sha256'], 'Previous report used a different installed binary')
        print('At checkpoints, answer y or yes, optionally followed by observations.',
              file=console, flush=True)
        notes = confirm(console, 'Confirm: persistent output not on the scanner USB bus, fixed ruler/edge/text/gray target installed, all other frontends closed, scanner electrically cold and physically HOME/idle. Stay present; stop with Ctrl+C on anomaly. For abnormal motion follow SAFETY power-cut procedure.')
        report['observations'].append({'before': args.start, 'note': notes, 'type': 'initial cold/physical confirmation'})
        if args.no_usb_capture:
            report['captures'].append({'disabled': True})
        else:
            status = subprocess.run(['sudo', str(ROOT / 'tools/usbmon_capture.sh'), 'status'], check=True, capture_output=True, text=True)
            require('No capture running.' in status.stdout, 'Existing capture; stop it at verified rest before campaign')
        fresh_handle = True
        for step in STEPS[args.start-1:]:
            require(not STOP, 'User interrupted campaign')
            if step.power_cycle_before and step.number > args.start:
                sane.close()
                if capturing:
                    capture_command('stop')
                    capturing = False
                note = confirm(console, f'Check preceding images through {step.number-1:02d} '
                               'and HOME/idle. Electrically switch scanner OFF then ON, '
                               'wait for stationary HOME. Do not merely reopen the frontend.')
                report['observations'].append({'before': step.number, 'note': note, 'type': 'power cycle physically confirmed'})
                for r in report['steps'][:step.number-1]:
                    if r['status'] == 'PENDING_VISUAL':
                        r['status'] = 'PASS'
                report['post_power_cycle_environment'] = preflight(directory, console)
                sane.open()
                require(loaded_backend() == report['driver'] and hashlib.sha256(Path(report['driver']).read_bytes()).hexdigest() == report['driver_sha256'], 'Backend changed after restart')
                fresh_handle = True
                segment = None
            if step.requires_all_previous:
                require(all(r['status'] in ('PASS', 'PENDING_VISUAL')
                            for r in report['steps'][:step.number-1]),
                        'All previous acquisitions must succeed before cancellations')
            if step.number in CHECKPOINTS:
                note = confirm(console, CHECKPOINTS[step.number] + f' Images: {directory}. Confirm HOME/idle and no anomaly.')
                report['observations'].append({'before': step.number, 'note': note, 'type': 'visual/physical'})
                for r in report['steps'][:step.number-1]:
                    if r['status'] == 'PENDING_VISUAL':
                        r['status'] = 'PASS'
                write_report(directory, report)
            if segment is None and not args.no_usb_capture:
                segment = directory / f'capture-from-{step.number:02d}'
                segment.mkdir()
                # A failed/interrupted capture start may still have created a capture.
                capturing = True
                entry = {'from': step.number, 'path': str(segment.relative_to(directory)) + '/usbmon/', 'started': now()}
                report['captures'].append(entry)
                try:
                    capture_command('start', segment)
                except BaseException:
                    safe_stop = False  # Never stop a possibly unrelated capture automatically.
                    raise
            current = report['steps'][step.number-1]
            expected_cal = 'fresh' if fresh_handle else step.calibration
            current['expected_calibration'] = expected_cal
            if expected_cal != step.calibration:
                current['calibration_adjustment'] = 'New handle: prior cache unavailable'
            current['capture'] = str(segment.relative_to(directory)) if segment else None
            current['status'] = 'RUNNING'
            write_report(directory, report)
            print(f'[{step.number:02d}/{len(STEPS)}] {step.dpi} dpi {step.mode}, '
                  f'{expected_cal}' + (' — early cancel' if step.cancel else ''),
                  file=console, flush=True)
            gray_path = None
            if step.gray_reference:
                gray_step = STEPS[step.gray_reference - 1]
                gray_row = report['steps'][step.gray_reference - 1]
                require(gray_row['status'] in ('PASS', 'PENDING_VISUAL'), 'Missing completed gray reference')
                gray_dir = Path(gray_row['prior_report']).parent if 'prior_report' in gray_row else directory
                gray_path = gray_dir / (gray_step.stem + '.pgm')
                step = select_threshold_crop(step, gray_step, gray_path)
                current['crop_px'] = step.crop_px
                current['threshold_reference'] = str(gray_path)
                write_report(directory, report)
            safe_stop = False
            current['timing_invocation'] = report['timing_invocation']
            try:
                acquire(sane, step, expected_cal, directory, log, JOURNAL, current,
                        cold=fresh_handle, campaign_origin=campaign_origin)
                safe_stop = True
            finally:
                # A user stop after verified normal/cancel return still stops the
                # campaign, but capture can close after the worker is joined.
                safe_stop = safe_stop or current.get('verified_rest', False)
                if prior_local is not None and 'campaign_offset' in current:
                    previous_end = prior_local.get('event_seconds', {}).get(
                        prior_local.get('terminal'))
                    if previous_end is not None and 'campaign_offset' in prior_local:
                        current['next_start_delay'] = round(
                            current['campaign_offset'] - prior_local['campaign_offset']
                            - previous_end, 4)
                prior_local = current
            if gray_path is not None:
                current['status'] = 'RUNNING'
                check = compare_threshold_crop(step, gray_step, gray_path, directory / current['image'])
                current['threshold_check'] = check
                require(check['passed'], 'Mixed-tone threshold comparison failed; inspect both images')
                current['status'] = 'PENDING_VISUAL'
                print(f"  Threshold comparison: {check['pixels'] - check['mismatches']}/{check['pixels']} matching pixels; stable tones passed", file=console, flush=True)
            if step.geometry_reference or step.white_reference:
                reference_number = step.geometry_reference or step.white_reference
                reference_step = STEPS[reference_number-1]
                reference_row = report['steps'][reference_number-1]
                require(reference_row['status'] in ('PASS','PENDING_VISUAL') and reference_row.get('image'),
                        'Missing completed full-width reference')
                reference_dir = Path(reference_row['prior_report']).parent if 'prior_report' in reference_row else directory
                reference_path = reference_dir / reference_row['image']
                compare = compare_partial_geometry if step.geometry_reference else compare_partial_shading
                current['status'] = 'RUNNING'
                current['partial_comparison'] = compare(step,reference_step,reference_path,directory/current['image'])
                print(f"  Partial comparison: {current['partial_comparison']}", file=console, flush=True)
                require(current['partial_comparison']['passed'], 'Partial image comparison failed; keep target fixed and inspect images')
                current['status'] = 'PENDING_VISUAL'
            fresh_handle = False
            write_report(directory, report)
            print(f"  {current['terminal']}; {current['sane_bytes']} SANE bytes; inspect {current.get('image','physical return')}", file=console, flush=True)
        note = confirm(console, f'Final check: image {STEPS[-1].number} and HOME/idle; '
                       'no mechanical anomaly. Confirm remaining visual checks.')
        report['observations'].append({'before': 'end', 'note': note, 'type': 'visual/physical'})
        for row in report['steps']:
            if row['status'] == 'PENDING_VISUAL':
                row['status'] = 'PASS'
        require(not STOP, 'Interrupted before campaign completion')
        report['outcome'] = 'COMPLETE' if all(r['status'] == 'PASS' for r in report['steps']) else 'PARTIAL'
    except (Exception, KeyboardInterrupt) as exc:
        report['outcome'] = 'STOPPED: ' + (str(exc) or type(exc).__name__)
        report['interrupted'] = STOP or isinstance(exc, KeyboardInterrupt)
        if current and current['status'] == 'RUNNING':
            current['status'] = 'FAILED'
            current['error'] = str(exc) or type(exc).__name__
        console_notice(console, report['outcome'])
    finally:
        try:
            if sane is not None:
                sane.shutdown()
        except Exception as exc:
            safe_stop = False
            report['outcome'] = 'STOPPED: close failed: ' + str(exc)
        if current and not safe_stop and 'log_offset_end' in current:
            # Preserve late worker diagnostics after close, without changing a failure to a pass.
            try:
                with log.open('rb') as f:
                    f.seek(current['log_offset_end'])
                    current['post_close_diagnostics'] = f.read().decode(errors='replace').splitlines()
            except OSError as exc:
                current['post_close_log_error'] = str(exc)
        if capturing and safe_stop:
            try:
                capture_command('stop')
                capturing = False
            except Exception as exc:
                report['outcome'] = 'STOPPED: capture stop failed: ' + str(exc)
        if capturing:
            console_notice(console, 'Capture left running. Verify physical rest, then '
                           'sudo ./tools/usbmon_capture.sh stop; follow docs/HARDWARE.md on anomaly.')
        report['capture_may_still_be_running'] = capturing
        report['ended'] = now()
        write_report(directory, report)
        console_notice(console, f'Report: {directory / "report.md"}')
    return 0 if report['outcome'] in ('COMPLETE', 'PARTIAL') else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign', choices=['custom-resolutions','partial-platen'], default='custom-resolutions')
    parser.add_argument('--list', action='store_true', help='Display scenario only; no SANE or hardware access')
    parser.add_argument('--output', type=Path, help='Existing persistent parent directory')
    parser.add_argument('--from', dest='start', type=int, choices=range(1, len(STEPS) + 1), default=1)
    parser.add_argument('--previous-report', type=Path, help='Earlier report.json with validated steps for a resumed campaign')
    parser.add_argument('--no-usb-capture', action='store_true', help='Explicitly omit passive USB capture')
    args = parser.parse_args()
    select_campaign(args.campaign)
    require(1 <= args.start <= len(STEPS), 'Start step outside selected campaign')
    if args.list:
        for s in STEPS[args.start-1:]:
            print(f'{s.number:02d} {s.dpi:4d} {s.mode:13s} {s.calibration:5s} {s.width}x{s.height} {s.usb} USB bytes' + (' CANCEL' if s.cancel else '') + (' mixed-tone crop from Gray' if s.gray_reference else ''))
        return 0
    require(sys.stdin.isatty(), 'Interactive terminal required; no piped authorization')
    require(args.output is not None and args.output.is_dir(), 'Specify an existing persistent directory using --output')
    require(ROOT not in (args.output.resolve(), *args.output.resolve().parents), 'Private validation output must be outside the repository')
    os.umask(0o077)
    require_console_evidence()
    directory = args.output.resolve() / ('opticbook4800-' + dt.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    directory.mkdir(mode=0o700)
    install_signal_handlers()
    # Preserve original console; capture both native stdout/stderr in one file.
    with os.fdopen(os.dup(2), 'w', buffering=1) as console, (directory / 'frontend.log').open('ab', buffering=0) as log:
        os.dup2(log.fileno(), 1)
        os.dup2(log.fileno(), 2)
        return campaign(args, directory, console)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Failure as error:
        print(error, file=sys.stderr)
        sys.exit(1)
