# Safety contract — OpticBook 4800

This document is the safety contract of the backend. It takes precedence over
throughput and over any attempt to run a new hardware sequence. A successful
simulation, an acknowledged USB transfer or a mathematical match with a
reference never proves mechanical safety. See [Architecture](ARCHITECTURE.md)
for component ownership and [Hardware](HARDWARE.md) for the protocol facts.

## Rules for users

- Read the image through SANE EOF, then let the backend finish the carriage
  return before cutting power or USB, or starting maintenance. A completed
  image is not proof that the carriage is at rest.
- Cancellation is a controlled operation, not an emergency stop. There is no
  validated software emergency STOP.
- If motion becomes abnormal, cut scanner power. Never push the carriage by
  hand.
- Do not bypass an uncertain-state refusal. Do not retry a failed powered
  recovery, delete or replace the shared lock, or power-cycle merely to make
  a scan start.
- Run frontends as an ordinary user, never with `sudo`. Use only one
  button-polling frontend at a time.
- Close every scanner application and wait for the carriage to be at rest
  before installing, upgrading or removing the package.

## Exclusive access

The installer provisions a single root-owned, non-user-writable lock inode at
`/var/lib/opticbook4800/scanner.lock`. The backend opens it read-only and takes
an exclusive `flock`; it never creates or replaces the inode. USB access is
granted independently, by udev/logind or the dedicated group (see
[Troubleshooting](TROUBLESHOOTING.md#access-and-permissions)). The lock covers
acquisition, button polling and passive live diagnostics.

Never replace the lock inode. Never substitute an edited log or diagnostic
record for live-state evidence: a log is not authorization to move the
carriage.

## Admission and referencing

Live controller state determines admission, together with in-memory origin
and recurrence tracking.

- **Recognized cold HOME:** initialize at rest, then establish the origin
  through the normal LockPosition procedure.
- **Recognized warm rested state:** verify the complete admission predicate.
  A prior origin can be reused only with process-local provenance; warm E1
  alone is not proof of a mechanical origin.
- **Eligible recognized cold off-HOME state:** one bounded standard recovery,
  followed by verified E1/HOME/idle and ordinary referencing. A second
  unresolved recovery is refused by the process-local recurrence gate.
- **Active or unknown state:** refuse before any material write. A failed
  status read means UNKNOWN, never zero and never motor idle.

```mermaid
flowchart TD
    Start["Exclusive access and fresh admission"] --> Admit{"Recognized admissible state?"}
    Admit -->|No| Refuse["Refuse without material writes"]
    Admit -->|Eligible cold off-HOME| Recover["One bounded HOME recovery"]
    Admit -->|Recognized HOME/rest| Scan["Prepare, reference and acquire"]
    Recover -->|Verified success| Scan
    Recover -->|Failure| Fault["Stop, report failure; UNCERTAIN if position unverified"]
    Scan -->|Hardware failure| Fault
    Scan -->|Early cancel at supported boundary| Cancel["Checked cancellation suffix"]
    Scan -->|Normal completion or late cancel| Finish["Checked transfer and return"]
    Cancel --> Rest{"HOME / idle / restored state verified?"}
    Finish --> Rest
    Rest -->|Yes| Release["Record rested outcome and release"]
    Rest -->|No| Fault
```

This is a policy diagram, not a motor-command sequence. No blind reset and no
automatic second recovery follows a fault.

### LockPosition

LockPosition establishes the optical reference through a forward HOME release
and a reverse return. The Linux policy uses equal programmed 2400-quarter-step
spans, distinct from the ordinary automatic-return parking. The shallow
count-end case requires the reviewed early release, observed reverse movement,
count-end, HOME timing and restored-state predicates. General count-only
homing is not accepted. Equal commanded spans assume actual symmetric steps.

### HOME recovery

The cold off-HOME recovery uses the observed 31200-quarter-step
sensor-terminated reference envelope, not an unconditional feed distance. The
HOME edge must be corroborated by idle and the checked restored state. The
recurrence gate clears only after a successful normal or cancel-rested
completion. The 31200-step envelope is not a generic count-only return.

The exact checked predicates and deadlines are in `lock_position`,
`home_recovery*` and `reference_io`.

## Completion and cancellation

After exact raw completion, the worker checks scan completion, passively
verifies HOME and idle, restores the rested control state and verifies it
independently. The USB claim and the lock stay held throughout. Frontend EOF
and material rest are separate outcomes.

Cancellation is signaled without touching the motor.

- During preparation or calibration it waits for the known main-image
  boundary.
- Early main-image cancellation is allowed only with a verified supported scan
  start, a successful prefix and more than 512 bytes remaining. It uses the
  checked outstanding-transfer closure and the existing automatic HOME return.
- Late requests can complete the ordinary return.
- The cancellation suffix issues no new MOVE or reset, and an I/O failure
  cannot enter it.

The transfer closure includes a 512-byte tail, USB-core `8D` closure and a
four-byte read. The backend keeps 15-ms and 3-ms pacing at the observed
boundaries, requires successful exact acknowledgements, and bounds core-close
polling to 16 reads while busy bits `0x0C` are set. It then checks stable
HOME/idle before releasing motor phase power and confirms an empty buffer and
zero VALIDWORD. A normal return uses two HOME/idle observations 50 ms apart;
a cancellation uses three samples 250 ms apart and further rest checks. Both
returns have bounded polling and monotonic deadlines (30 s, allowing for an
in-flight observation). A deadline is not a physical emergency stop.

## Failure and UNCERTAIN

A failed or short required USB response, persistent busy, missing HOME or
power loss ends the suffix without further writes and without automatic
retry. On a potentially moving, uncertain failure the backend stops issuing
commands and reports `UNCERTAIN`. It does not improvise a return.

- If motion is abnormal, cut power. Never push the carriage by hand.
- Inspect at rest and obtain verified physical recovery when necessary.
- Never power-cycle or start a new process simply to bypass a recovery
  refusal. Process death can lose in-memory incident provenance.
- A log, a successful USB write, the HOME bit alone or an elapsed timeout
  cannot reconcile an unresolved incident.

Host presentation failures do not by themselves replace the checked hardware
return path.

## Standby and wake

Firmware standby is armed or disarmed only on explicit request, under the
shared lock, with fresh stationary-state checks.

- GPIO20/19 correspond to masks `0x08` and `0x04` in `REGA6`; `REGA7=0x8F`
  identifies them as outputs. Arming clears these bits in order; disarming
  sets them.
- The backend preserves unrelated outputs (including the 600-dpi `0x80` bit),
  verifies the output mask and stops on a failed acknowledgement or readback.
  It never substitutes a whole GPIO byte for a checked change.
- Cold HOME arming can initialize E1 without lamp or motor activity; cold
  disarming is a no-op.
- A scan from a recognized configured idle state must verify standby disarm
  before motion. An already disarmed state is write-free. If the attachment
  disappears during disarm, the scan fails before movement and does not retry
  on a new attachment.
- The reference idle policy is about five minutes of host delay followed by
  five minutes of firmware countdown. Do not deliberately acquire at the
  expiry boundary.
- The backend owns no idle timer and never starts a wake or a scan from
  descriptor polling. The frontend owns that policy. If the USB device
  disappears in deep standby, wake the scanner with a physical button.

## Known limits

The following are not established, and are not a reason to run fault
experiments:

- mechanical clearance behind the carriage and lost-step behavior;
- behavior with a failed HOME sensor;
- buffer-full pressure and motor backtracking;
- exact electrical semantics of the standby GPIOs and near-expiry races;
- reuse of an attachment identity that was not observed.

Do not reproduce incidents or deliberately challenge the mechanical limits to
qualify routine changes. Use synthetic fault injection instead. Offline
comparisons must never be used to weaken these rules.
