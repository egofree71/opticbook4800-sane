# SPDX-License-Identifier: GPL-2.0-or-later

"""Reading helpers for the backend's persistent scanner.log in the tests.

Format (sane/backend/opticbook4800/opticbook4800_log.h):
``<timestamp> <pid> LEVEL component: text``. Session transitions are the
lines of component ``session``; their text is the event name.
"""
import re
from pathlib import Path

LINE = re.compile(r'(\S+) (\d+) (ERROR|WARN|INFO|DEBUG) ([a-z0-9]+): (.*)')


def lines(source, strict=True):
    """Parsed (timestamp, pid, level, component, text) tuples.

    A malformed line fails the test, unless strict is false: a poller that
    reads while the backend appends may see a torn last line and skips it.
    """
    text = source.read_text() if isinstance(source, Path) else source
    parsed = []
    for line in text.splitlines():
        match = LINE.fullmatch(line)
        if match:
            parsed.append(match.groups())
        elif strict:
            raise AssertionError('Malformed scanner.log line: %r' % line)
    return parsed


def events(source, strict=True):
    """Session event names in order (a Path or the text of the file)."""
    return [text for _, _, _, component, text in lines(source, strict)
            if component == 'session']


def texts(source, component):
    """Texts of one component in order."""
    return [text for _, _, _, c, text in lines(source) if c == component]
