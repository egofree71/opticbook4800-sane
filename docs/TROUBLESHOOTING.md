# Troubleshooting and diagnostics — OpticBook 4800

Run every command as an ordinary user, with the scanner at verified rest and no
other scanner application open. If anything moves abnormally, follow
[Safety](SAFETY.md) rather than retrying to collect more data.

## First checks

```sh
scanimage -L
scanimage -d opticbook4800:opticbook4800 -A
SANE_DEBUG_OPTICBOOK4800=3 scanimage -L
```

Enumeration is not proof that scanning is authorized or functional. Diagnostics
go to stderr, never into the image on stdout.

| Symptom | Likely cause and what to do |
| --- | --- |
| `scanimage -L` does not list the scanner | Check that the scanner is powered and that `lsusb` shows `07b3:1301`. Then check the USB permissions (next section). If the scanner was in deep standby, wake it with a physical button. |
| `Device busy` | Another scanner application or button poller holds the scanner lock, or an earlier image has not been read to EOF. Close the other consumer, or read the previous image to the end. |
| A scan is refused with a message about an unestablished carriage position | The backend found a state it does not recognize as safe. Do not retry in a loop and do not remove the lock. Follow [Safety](SAFETY.md#admission-and-referencing). |
| Permission denied on the USB device | See [Access and permissions](#access-and-permissions). |
| An error appears after a cycle although `scan-busy` is false | Read the `last-cycle-failed` option and the log. A false `scan-busy` is not proof of hardware health. |

## Access and permissions

| Object | Policy |
| --- | --- |
| `70-opticbook4800.rules` | Adds `uaccess` for the active local logind session before seat ACL processing |
| `99-opticbook4800.rules` | USB `07b3:1301`, `root:opticbook4800`, mode `0660` |
| `/var/lib/opticbook4800` | Root-owned directory, `0755` |
| `scanner.lock` in that directory | Root-owned regular single-link file, `0644`, opened read-only and exclusively flocked |
| Shared diagnostics | Restricted group log, separate from the lock |
| Private fallback diagnostics | `$XDG_STATE_HOME/opticbook4800/scanner.log`, or `~/.local/state/opticbook4800/scanner.log` |

On a logind desktop the active local session normally needs no group
enrollment. For headless or non-logind use, an administrator can authorize an
account explicitly:

```sh
sudo usermod -aG opticbook4800 USER
```

Replace `USER` with the intended account and renew its session. The package
does not guess which user to enroll. Never make the device world-writable and
never use a per-user scanner lock: an ordinary user can acquire the advisory
lock but cannot write or replace the inode, and USB access is checked
independently. Never change backing mounts while clients are active. Private
log directories use mode `0700` and files `0600`.

A device-specific udev `change` event refreshes permissions; it does not reset
the scanner or its power. If the refresh fails, reconnect the scanner only at
verified physical rest.

## Logs

| `SANE_DEBUG_OPTICBOOK4800` | Console detail |
| --- | --- |
| 0 or negative | Errors |
| 1 (default) | Errors and warnings |
| 2 | Plus information and session events |
| 3 or higher | Plus debug, register observations and timing |

While a scan journal is attached, the optional rotating `scanner.log` keeps at
least INFO. It records session outcomes such as `SCAN_RESTED`, `CANCEL_RESTED`
and `UNCERTAIN`. A normal cancellation is not a failure. Logging is not a
recovery interlock: a missing or edited log is never authority to move the
carriage.

Unexpected exceptions retain their phase and first-error context and are
translated at the SANE boundary to `NO_MEM` or `IO_ERROR`.

## AFE calibration limits

The calibration summary records the RGB gain codes, offsets, white peaks at
minimum gain (16-bit ADC units), and affected channels for each limit (`-`
means none). A zero white peak is unavailable or unlit; consult the completion
status and any error diagnostics. In earlier versions, all AFE limits were
reported as `CLAMPED: image quality is suspect`.
The summary is available in `scanner.log`, or in the console with
`SANE_DEBUG_OPTICBOOK4800=2`. Limits are recorded across the entire
feedback sequence; the displayed offsets are the final values, so an offset
limit can be reported even when the final offset is within range.

An unreachable gain target alone is informational: the gain is at its hardware
ceiling, and a successfully built shading table compensates the measured white
level. A low optical signal can still reduce image quality, and shading cannot
recover lost detail. Minimum-gain saturation or offset limits remain
warnings and prevent calibration reuse. If images have noise, a color cast or
clipping, report the calibration summary together with the scan settings.

## Reporting a problem

Open an issue and include:

- the package version and the distribution;
- the installed binary path, its SHA-256 and its ELF Build ID
  (`readelf -n`), not just a version string;
- the relevant stderr output at `SANE_DEBUG_OPTICBOOK4800=3`;
- the last session events from `scanner.log`;
- the frontend and its settings (mode, resolution, area).

Review logs for personal information before sharing them. Stop on abnormal
motion, a failed return or an uncertain physical state.
