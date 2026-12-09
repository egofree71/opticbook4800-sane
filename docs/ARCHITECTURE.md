# OpticBook 4800 — architecture

The standalone SANE backend `libsane-opticbook4800.so.1` supports USB `07b3:1301`
(GL845) through the ordinary SANE dll loader. It does not change the upstream
Genesys backend. The reference is SANE 1.4.0. See [Hardware](HARDWARE.md),
[Image pipeline](IMAGE_PIPELINE.md) and [Development](DEVELOPMENT.md).

### Terminology

| Term | Meaning in this backend |
| --- | --- |
| SANE | Scanner API used by applications and implemented by this backend |
| GL845 | Scanner controller handling image acquisition, memory and motor control |
| HOME | Carriage reference sensor; its reported state alone is not proof of safe rest |
| E1 | Controller register/SDRAM initialization profile |
| LockPosition | Bounded carriage referencing procedure establishing the scan origin |
| AFE | Analog front end; gain and offset settings used during calibration |
| SDRAM / AHB | Synchronous dynamic RAM for image/table data; Advanced High-performance Bus used to address it |
| SCAN / SCANFSH | Controller scan-control and scan-finished indications; not motor-rest guarantees |
| ScanProfile / SessionProfile | Horizontal optical window and sensor timing/electrical family, respectively |
| ScanPlan | Immutable acquisition and presentation geometry derived from a SANE request |

## Standard acquisition

```mermaid
flowchart TD
    Frontend["SANE frontend"] --> Device["SANE Device and worker"]
    Device --> Acquirer["MaterialAcquirer"]
    Acquirer --> Prepare["Exclusive access, live admission and referencing"]
    Prepare --> Pipeline["ScanPipeline"]
    Pipeline --> Owner["ScanOwner"]
    Owner --> Calibration["Calibration or cache restore"]
    Owner --> Port["BoundedScanUsbPort"]
    Calibration --> Port
    Pipeline --> Frame["FrameAcquisition and bulk source"]
    Frame --> Port
    Port --> Transport["Exclusive USB transactions"]
    Transport --> Hardware["Real libusb or synthetic GL845"]
    Frame --> Raw["Shared raw frame"]
    Raw --> Presentation["Host presentation"]
    Presentation --> Device
```

The SANE adapter manages the application-facing lifecycle. The shared material
acquirer owns admission and USB lifetime; the runtime and pipeline execute a
single scan. Hardware operations are mediated by the bounded port. Host image
processing runs without hardware access.

The backend acquires the selected rectangle, including the raw margins needed
for registration and resampling. A full-page request uses the full acquisition.
Preview is advisory and uses the same resolution and rectangle acquisition path.
Color acquires RGB8; Gray and Lineart acquire
green-filtered gray8. Lineart is thresholded in software, not a separate
hardware mode. Calibration always acquires RGB16.

### Profile selection

`ScanProfile` identifies a fixed horizontal window and calibration variant.
`SessionProfile` selects the sensor timing and electrical family.
For requested resolution R, the native acquisition densities are:

| Requested dpi | Optical profile | Sensor speed | Native X/Y (dpi) |
| --- | --- | --- | --- |
| 100 | FULL_PLATEN_100 | Speed4 | 100/300 |
| 101–150 | FULL_PLATEN_150 | Speed4 | 150/300 |
| 151–300 | FULL_PLATEN_300 | Speed4 | 300/300 |
| 301–600 | FULL_PLATEN_600 | Speed2 | 600/R |
| 601–1200 | FULL_PLATEN_1200 | Speed1 | 1200/R |

`ScanPlan` derives the raw window, motor feed bounds, transfer budget and
output geometry from the selected resolution and rectangle before live
admission. It accounts for registration, absolute sampling phase and smoothing
neighbors. All stages consume the same immutable plan. No production stage substitutes a
native plan when one was not supplied. The bulk source independently derives the expected
byte budget, and the port checks the exact descriptor against the plan.
Planning is pure arithmetic, not permission to move the scanner.

SANE exposes integer resolutions from 100 to 1200 dpi. Each selected axis
must span at least 12.7 mm in SANE fixed-point coordinates, checked at
`sane_start()` rather than during individual option edits. Crop bounds, native
geometry and the resampling policy are detailed in IMAGE_PIPELINE.md;
controller encoding and feed constraints are in [HARDWARE.md](HARDWARE.md).
Calibration reuse is keyed by optical profile and hardware mode rather than
output resolution or crop alone.

### Acquisition lifecycle

1. **Reserve resources.** Under the `Device` mutex, `sane_start()` validates
   the request and reserves adaptive-threshold scratch if needed. The acquirer
   takes the shared scanner lock before claiming the matching USB device.
   The worker then computes the plan and reserves the raw frame and presenter
   before live admission or recovery.
2. **Admit and reference.** Read the live controller state. Perform the single
   eligible cold off-HOME recovery if needed. Select cold E1 initialization or
   warm preparation and establish or verify the mechanical origin through the
   ordinary LockPosition policy.
3. **Prepare the session.** `ScanPipeline` calls `ScanOwner` directly for
   checked timing, sensor, AFE and powered-session setup.
4. **Calibrate or restore.** On a cache miss, run the five preliminary reads
   and dark/bright acquisitions, apply AFE feedback and upload shading tables.
   On an eligible hit, restore the cached final AFE words and shading table
   using the same checked writers, without starting calibration again.
5. **Start the image.** Position the carriage, install the selected optical
   window and stage image registers and motor tables. Check fresh snapshots
   before and after the main scan trigger.
6. **Receive and present.**
   - Submit the checked AHB descriptor and receive the exact raw byte budget.
     Positive short bulk completions consume only their actual bytes; zero
     counts, errors and incomplete stage totals fail.
   - Advance an atomic raw-byte watermark as blocks arrive.
   - A separate host thread aligns, reduces, crops and packs ready rows; it
     publishes only an immutable output prefix to SANE. The USB worker does
     not wait for the frontend or presenter during image reception.
   - Verify transfer finish and join presentation before committing image
     completion. Independently verify passive HOME/motor-idle and restore the
     rested register state. Record `SCAN_RESTED`, or `CANCEL_RESTED` after a
     successful checked early-cancellation suffix.
7. **Release.** Hold USB ownership and the scanner lock until material
   finalization and release. Buttons stay suppressed until release. Retain a
   successful calibration only after successful material completion. A new
   start following EOF or cancellation waits interruptibly for release.

## Module responsibilities

Production C++ modules live in `sane/backend/opticbook4800/` and
`sane/standalone/`. Names below omit the `opticbook4800_` prefix unless noted.
The corresponding headers define the interfaces and preconditions.

### SANE adapter (`sane/standalone/`)

| Module | Responsibility |
| --- | --- |
| `sane_backend` | SANE entry points, hardware acquirer and process-lifetime cancellation channel |
| `sane_device` | Options, parameter negotiation, worker, frame ownership, SANE read/select-fd and presentation |
| `material_acquirer` | Exclusive lock/USB lifetime, live admission, eligible recovery, calibration reuse and invocation of `acquire_scan()` |
| `sane_buttons`, `libusb_buttons` | Read-only native button events; the frontend decides whether to start a scan |

### Acquisition core (`sane/backend/opticbook4800/`)

| Module or family | Responsibility |
| --- | --- |
| `scan_runtime` | Admission-dependent preparation, acquisition and terminal disposition |
| `scan_journal`, `session_event`, `scan_timeline` | Shared lock, in-memory session state, optional diagnostics and timing |
| `e1_core`, `e1_profile`, `lock_position`, `home_recovery*`, `reference_io`, `standby` | Bounded initialization, distinct referencing/recovery policies and stationary standby control |
| `scan_plan`, `scan_start_reference`, `scan_session_reference`, `scan_stage_tables`, `timing_profile` | Pure geometry, profile data, register batches and comparison rules |
| `scan_pipeline` | Single-use stage coordinator and image completion/cancellation disposition |
| `scan_owner`, `scan_setup`, `scan_observer` | Stage preconditions, initial setup and fresh read-only observations |
| `scan_usb_port`, `scan_control` | One bounded port owning allowed writes, stage state, failure latch, transfer budgets and motor/scan control |
| `usb_transport`, `usb_pacing`, `usb_device`, `usb_protocol`, `registers` | Exclusive libusb transport, framing, device matching, pacing and named controller fields |
| `motor_tables`, `motor_audit` | Pure motor curve/feed arithmetic and reference predicates |
| `calibration`, `calibration_control`, `calibration_usb`, `shading_usb` | RGB16 calibration sequence and restricted start, clear, transfer and shading operations |
| `afe_feedback`, `afe_gain`, `afe_usb`, `shading` | Feedback and shading arithmetic; bounded AFE serialization |
| `image_read_reference`, `image_usb`, `bulk_source`, `acquisition` | Main-image descriptor validation and exact frame reception |
| `sane_geometry`, `image_modes`, `adaptive_threshold`, `opticbook4800.{h,cpp}` (no prefix) | Pure geometry, registration, reduction, thresholding and raw window arithmetic |
| `scan_diagnostics`, `log`, `exception_report`, `environment` | Non-authorizing diagnostic information and exception reporting |
| `build_gates` | Compile-time compatibility of runtime capabilities |

### Why some boundaries remain

- Dependency direction is maintenance → backend: tools and fixtures consume
  backend interfaces; production code does not depend on them.
- The pipeline delegates through `ScanHardwareStages`, implemented directly by
  `ScanOwner`. The owner is responsible for fresh guard observations; the
  bounded port enforces allowed writes, counters, stage order and byte budgets.
  Software progress is not a substitute for a fresh register read.
- `ScanRegisterObserver` is read-only. `ScanSetup` and calibration start/clear
  helpers have restricted capabilities. A SCAN clear is not a motor STOP.
- `FrameAcquisition` assembles exact blocks; the bulk source validates the
  separately acknowledged read request. Neither owns a second scan lifecycle.
- LockPosition and HOME recovery share register framing and observation helpers,
  but retain distinct movement authorization, write allowlists, budgets and
  terminal policies. Main acquisition has its own bounded transport policy.
- Diagnostic helpers use already-observed evidence, not additional USB requests
  or changes to the control flow.

### Profile data and readable control sequences

Profile tables are data and pure validation helpers, not autonomous USB
executors. The port applies ordered, checked per-profile overrides and
plan-derived geometry before programming a batch. Guard tables preserve ordered
fresh reads and stop at the first mismatch. Readback expectations remain
independent of programmed batches where they serve as safety oracles.

The port tracks register-control milestones separately from remaining transfer
bytes: a calibration read can have an outstanding bulk payload even after its
start milestone is cleared. Shading upload acknowledgement and payload
completion are also distinct.
A terminal failure cannot be cleared merely because a local milestone is
complete. The owner/port boundary preserves both software phase and live
hardware checks.

## Calibration, memory and image ownership

Calibration orchestrates a single seven-stage RGB16 sequence. The owner and
port enforce stage-specific preconditions and transfer sizes. Host AFE and
shading calculations are separate from their USB writers. The final reusable
result contains AFE settings and shading data, not acquired image rows.

`MaterialAcquirer` retains at most one eligible successful calibration per open
handle and attachment. It does not hold USB between pages, run a timer or
share a cache between processes. Cold state, observed attachment loss/change, cancellation or an unsuccessful
request invalidates reuse; normal admission checks the
remaining eligibility conditions. See the [calibration reuse policy](HARDWARE.md#calibration-and-selected-areas).

The acquirer reserves one raw frame and creates the progressive presenter.
`Device` retains shared frame ownership through SANE delivery. The worker
fills the planned raw-frame allocation directly; host presentation aligns RGB lanes,
corrects Speed1 stagger, reduces Y then X at absolute page phase and crops or
packs output in place. Native axes need no reduction. Adaptive Lineart uses a
bounded row ring and accumulators rather than a second full-frame buffer.
The reader sees a stable prefix; EOF requires checked raw and presentation
completion, but does not itself certify mechanical rest.

Memory scales with the selected window and resolution. A full-page 1200-dpi
color scan needs roughly 431 MB for the raw frame. Preparation reserves and
touches raw-frame pages before acquisition vendor requests to reduce allocation
risk during movement. Calibration buffers, motor/shading data and bounded
host presentation scratch are separate from the raw frame; frontend copies
are additional and outside backend ownership. Reservation does not eliminate
OS OOM or overcommit risks. See IMAGE_PIPELINE.md for exact dimensions and
processing.

## Error, cancellation and recovery boundaries

### Recovery policy boundary

The installer provisions a single root-owned, non-user-writable lock inode at
`/var/lib/opticbook4800/scanner.lock`. The backend opens it read-only and uses
exclusive `flock`; it never creates or replaces the inode. USB access is
independently granted by udev/logind or the dedicated fallback group. The lock
covers acquisition, button polling and passive live diagnostics.

Live controller state determines admission, with in-memory origin and
recurrence tracking. Unknown or active states refuse before writes. An eligible
cold off-HOME state may enter the bounded one-MOVE recovery once, followed by
ordinary referencing after verified success. No blind reset or automatic
second recovery follows a fault. An unresolved incident requires the physical
recovery conditions in HARDWARE.md; a diagnostic log is never authorization.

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

This is a conceptual policy diagram, not a motor-command sequence. There is
no validated emergency STOP. Host presentation failures do not by themselves
replace the checked hardware return path. HARDWARE.md defines the exact acceptance criteria
and physical recovery procedure; transfer success alone is never proof of rest.

### Cancellation and peripheral operations

- `sane_cancel()` signals a process-lifetime `CancelChannel` without touching
  a potentially destroyed handle. It wakes select-fd readers; it does not
  interrupt a USB call or directly command the motor.
- The worker observes one borrowed cancellation token. Calibration cancellation
  is deferred to a known main-image boundary. Early image cancellation follows
  the checked suffix; a late request may allow normal completion. After EOF or
  cancellation, a new start waits for release while preserving the previous flag.
  A cancellation generation allows a new request to interrupt that wait.
  Unread active frames and external lock contention return `DEVICE_BUSY`.
- `scanner-present` and `scanner-connection` enumerate descriptors without
  claiming USB. Absence differs from enumeration failure. Observed attachment
  changes invalidate calibration and button continuity.
- Firmware standby is an explicit stationary action, not a timer or service in
  SANE. It uses the same exclusive lock and live idle checks. Cold HOME arming
  may initialize E1 without motor/lamp activity; cold disarming is a no-op.
  Admission disarms and verifies the standby GPIO outputs in recognized
  configured idle states; cold E1 preparation checks the outputs before motion.
  See [standby safety](HARDWARE.md#standby-and-wake). No automatic
  wake or scan is initiated by presence polling.

## Logging boundary

All diagnostics use `logging::log` on stderr. While a scan journal is attached,
`DiagnosticLog` also records timestamped events in `scanner.log`: the separate
restricted group log directory when available, otherwise private XDG state.
`SessionEvent` names the in-memory lifecycle transitions; the optional file
never grants admission. `ScanTimeline` records transition times, not USB-loop
samples. The acquirer reports its result before releasing the lock. Logging
must not throw or alter hardware control flow.

### Exception boundary

There are three layers of exception containment:

- **Components:** convert unexpected exceptions to a latched refusal and retain
  the first exception per thread. Expected runtime guard/USB failures keep
  their own refusal message; no exception is interpreted as device data.
- **Acquisition:** report the exception with phase and last session event before
  the journal and log sink are released, then follow the normal failure policy.
- **SANE worker and entry points:** catch escaping failures, release resources
  and translate exceptions at the SANE boundary into `NO_MEM` for allocation
  failure or `IO_ERROR` otherwise. The lock-free cancellation path is separate.

Exception reporting uses a bounded fixed buffer, so it can still describe an
allocation failure. The [diagnostic guide](DEVELOPMENT.md#diagnostics) explains the reporting policy.
An ordinary USB claim busy error may be retried for up to one second;
this does not authorize retrying transfers or movement commands.

## Build and validation separation

The hardware backend and simulation use the same production plan, owner, port,
material admission and image-processing code. The hardware build links real
libusb; the simulation uses a synthetic GL845 and failing libusb stubs, without
usable real-device transport. The two builds are mutually exclusive.

The runtime, transport, journal, referencing and processing modules compile
separately. The SANE adapter and maintenance/test utilities consume their
interfaces. `tools/opticbook4800_sources.py` defines the common runtime and SANE
adapter source sets. The ELF library exposes only the SANE entry points and
retains process-local provenance across unload/reinitialization (see
[library lifetime](DEVELOPMENT.md#library-lifetime-and-elf-exports)).

Unit, fault-injection and simulated USB transcript tests protect software
contracts, including transfer ordering, failures and admission. Optional
reference-capture tests check protocol and calibration data offline. None
establishes mechanical safety or physical image quality on its own. See
[Development](DEVELOPMENT.md#validation-and-limitations) for the physical validation scope; see DEVELOPMENT.md
for build and test commands.
