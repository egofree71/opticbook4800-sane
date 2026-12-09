---
name: Bug report
about: Report a problem with the driver. Cut scanner power first if the carriage moved abnormally.
title: ''
labels: ''
assignees: ''
---

If the carriage moved abnormally, cut scanner power and follow
docs/SAFETY.md before anything else. Do not retry to collect more data.

**What happened**
<!-- What you did, what you expected, what you got. -->

**Setup**
- Package version (`dpkg -l opticbook4800-sane` or `rpm -q opticbook4800-sane`):
- Distribution and desktop:
- Frontend and settings (mode, resolution, area):
- Binary SHA-256 and Build ID (`readelf -n` on the installed library):

**Logs**
<!-- stderr from `SANE_DEBUG_OPTICBOOK4800=3 scanimage ...` and the last session
events from scanner.log. Remove personal information before pasting. -->

**State of the scanner**
<!-- Was the carriage at rest before and after? Did the backend report
UNCERTAIN, SCAN_RESTED or CANCEL_RESTED? -->
