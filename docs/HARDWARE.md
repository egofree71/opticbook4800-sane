# Hardware and interoperability — OpticBook 4800

This document describes the hardware facts needed to understand and maintain
this backend. Observed USB transactions, reconstructed arithmetic, published
controller specifications and Linux physical results are different kinds of
evidence. A mathematical match or acknowledged USB transfer is not proof of
mechanical behavior. See [Architecture](ARCHITECTURE.md) for ownership and
[Development](DEVELOPMENT.md#validation-and-limitations) for validation scope.

The equations and register descriptions below explain the production code;
they are **not** manual register-programming or motor-replay procedures.

## Device and sensor

| Item | Finding |
| --- | --- |
| Device | Plustek OpticBook 4800, USB `07b3:1301` |
| Controller | Genesys Logic GL845, high-speed USB 2.0 |
| Optics | CCD, LED illumination, 1200 dpi optical resolution |
| Analog front end | Register layout and gain response compatible with AD9826; actual chip unverified |
| Memory | 64-Mbit SDRAM, allocated according to acquisition mode |

The OpticBook 3800 is not a safe substitute: its illumination and clock
profile differ. For example, the 4800 uses `REG0B=0x4A` (40 MHz), whereas
SANE 1.4.0 uses `0x2A` (30 MHz) for the 3800. Neither shared ASIC family nor
matching USB register names establish hardware compatibility.

## USB transport

| Endpoint | Use |
| --- | --- |
| Control endpoint | Register reads/writes, AHB descriptors and USB-core status |
| `0x02` | Bulk OUT, table data |
| `0x81` | Bulk IN, calibration and image data |
| `0x83` | Interrupt IN, one-byte physical button reports |

The observed Genesys register framing agrees with the pinned SANE USB
implementation:

- Vendor OUT `0x40/0x04`, value `0x0083`: ordered 8-bit register address/value pairs.
- Vendor IN `0xC0/0x04`, value `0x008E`, index `(address << 8) | 0x22`:
  two bytes, the register and expected marker `0x55`.

`0x8C` is used for clock-index/value controls. ASIC registers `0x51`,
`0x3A[0]` and `0x3B` encode an indirect 9-bit AFE write. AFE reads use
`0x50`, `0x46[0]` and `0x47`; `REG41.FEBUSY` indicates access busy.
External latch/readback semantics are not established.

The backend uses monotonic 100 µs pacing after control-IN, including
failed reads. The reference control-IN gaps were at least 106.8 µs over
3,409 observed completions. Earlier shorter gaps coincided with STALLs;
causality is not established. Failed or ambiguous transfers do not trigger
an automatic write retry.

The AHB control request uses `bRequest=0x04`, `wValue=0x0082` and an
eight-byte little-endian descriptor (32-bit address followed by 32-bit
length). The index distinguishes ordinary/calibration reads (0), uploads
(1) and main-image reads (8). The USB-core request `0x0C` is separate
from ASIC register access; core index `0x20` supplies the acknowledgement
marker and index `0x18` the transfer status. Uploads can report `0x0A`
before `0x02`; bounded status polling does not retransmit the payload.
The runtime uses 64 KiB bulk-IN requests at all resolutions (not a USB
or ASIC limit).

AHB descriptors specify address and logical length separately from bulk
payload. Uploads can have block-aligned padding; positive short reads
advance only by the actual returned length. An unsuccessful, malformed,
zero-length or incomplete required transfer is not a successful stage.

### AHB areas

| Address | Observed purpose |
| --- | --- |
| `0x10000000` | Motor slot 0 on upload; also an image/calibration read area in the relevant descriptor context |
| `0x10004000` | Motor slot 1 |
| `0x10008000` | Motor slot 2 (256-word prefix) |
| `0x1000C000` | Motor slot 3 |
| `0x10010000` | Motor slot 4 |
| `0x01000000` family | Gamma tables |
| `0x10014000` | Interleaved shading table |

Slots 0/1 contain identical 1024-word tables; slot 2 contains their first
256 words. Slots 3/4 match each other in all 21 observed paired uploads.
Their addresses alone do not establish movement direction.

### Controller fields and initialization

| Register | Meaning / interpretation |
| --- | --- |
| `02` | Motor power, automatic HOME, fast feed and direction controls; enabling these fields can have material consequences. |
| `03` | Lamp power and lamp watchdog; not a complete explanation of firmware standby. |
| `06` | Scan mode and software power-cycle marker (`PWRBIT`), not a power-rail switch. |
| `0B` | Clock and SDRAM configuration. |
| `0E`, `0F` | Reset and move command registers, respectively; not interchangeable with status. |
| `40`, `41` | Controller and motor flags, HOME, buffer-empty, scan-finished and power marker. No single bit establishes rest. |
| `6C`, `6E` | GPIO levels and direction enables; pin readback is not necessarily a latch. |
| `42..45` | `VALIDWORD` occupancy indication; interpretation is conditional on selected banks. |

The cold E1 profile performs model-specific controller setup. The observed
refresh initialization includes disabling/enabling SDRAM, `REGA2.RFHSET`
and a 100-ms wait. The driver verifies the resulting state before movement.
The initial reference attachment HOME reading was recorded after configuration;
it does not establish the unconfigured power-on state.

CCD timing changes by speed family. In complete 150/300/600-dpi observations,
`REG16..19` differ between initialization and scan timing. Zeroes in
`REG10..15` do not establish absence of CCD exposure. The implementation
retains profile-specific timing rather than applying generic CCD defaults.

## Motor arithmetic and scan planning

The motor code (`opticbook4800_motor_tables.*`, `opticbook4800_scan_plan.h`)
contains pure, tested calculations separate from movement authorization.
A motor table represents periods, not positions or directly measured speeds.

### Motor curves

For 1024 entries indexed from 0 to 1023, the implemented rate shape is

```text
rate[i] = floor(B * (i / 1023)^(100/C)), i >= 1
rate[0] = max(1, floor(0.40 * rate[1]))
period[i] = floor(K / rate[i])
```

| Family | B | C | K |
| --- | ---: | ---: | ---: |
| SLOW | 16000 | 170 | 3333333 |
| LOCK | 6800 | 220 | 2500000 |
| RETURN | 13600 | 170 | 3333333 |
| HOME | 13600 | 170 | 2500000 |

For SLOW, the tail from the first period at or below the specified cap
is set to that cap; if none crosses, the final word is replaced. The
production cap range is 437–11000. Preserve the truncation of the rate
before reciprocal division. The output words are little-endian 16-bit.

Independent offline reconstruction matched 63,744 words in 69 observed
300-dpi curve transfers with no differences. The underlying scale is not
an independently measured physical clock. The HOME family additionally
matched the observed recovery table. These comparisons support the
numerical model, not arbitrary movement safety.

### Feed count encoding

`FEEDL` is a residual, not the total travel. For the supported `REG9D=0x04`
selector there are eight quarter-steps per ramp group across both ramps.
With the production planner's supported positive counts:

```text
n = min(floor(S/8), 255)
REG6A = n
FEEDL = S - 8*n
```

The residual must be nonzero and fit 20 bits; the pure feed encoder also
limits S to 32000, with stricter profile-specific bounds in the scan plan. The general group factor is
`2 * (1 << ((REG9D >> 1) & 7))`, but other selectors are not supported by
this backend. For example, a 2400-quarter-step span gives 255 groups and
360 residual steps. Changing FEEDL alone with stale ramp groups changes
travel. Readback corroborates the encoded fields, not actual carriage
position or a guarantee against lost steps.

### Custom resolutions (RE-CUSTOM-DPI-01/02/03)

<a id="re-custom-dpi-01"></a>
<a id="re-custom-dpi-02"></a>
<a id="re-custom-dpi-03"></a>

Let R be the requested integer dpi. X is the smallest supported optical
profile not below R (100/150/300/600/1200), and Y = max(300, R). The native
horizontal widths are 850/1276/2550/5100/10200 pixels. The calibration uses
the fixed optical profile; the main acquisition uses dynamic Y.

| Speed family | Line period | LINESEL |
| --- | ---: | --- |
| Speed4 (X ≤ 300) | 3500 | 0 |
| Speed2 (X = 600) | 5500 | 0 |
| Speed1 (X = 1200) | 11000 | 1 in RGB; otherwise 0 |

The calculated main cap is `floor(period*(LINESEL+1)*Y/2400)`; main
STEPNO is `floor(first plateau index/4)+1`. For full-page acquisition,
calibrated positioning uses `706` (RGB) or `754` (gray), subtracting four
times both bright and main STEPNO. Direct positioning after calibration
reuse uses `3100` (RGB) or `3148` (gray), subtracting four times main STEPNO.
These are model-specific quarter-step arithmetic, not independently measured
absolute positions. Selected-area plans add the bounded origin shift.

Linux full-page LINCNT is `floor(11.7*Y)` plus `ceil(48*Y/1200)` for RGB,
plus one guard row (five in Speed1, including parity lookahead). The
Windows convention may round the page and lane offsets differently.
The immutable plan checks source coverage, feed limits, memory fields
and exact byte budget. A mathematically valid plan is not a live admission.

## SDRAM and flow control (RE-MEMORY-01)

<a id="re-memory-01"></a>

The observed main scan partitions SDRAM into six 665-Kword banks in RGB,
or two 1996-Kword banks in gray (addresses repeated across color bank
fields). Bank monitoring uses `F8=05` for RGB and `F8=23` for gray.

For image bytes per line `BPL`, the main-image formula implemented by
`detail::main_memory_layout` is:

```text
MAXWD = 4*W - 1 + floor(BPL/(4*d))
W = 665 (RGB) or 1996 (gray)
d = 6 (RGB) or 2 (gray)
```

The controller describes MAXWD in units of four 16-bit words of free
space. In the main modes the threshold corresponds approximately to
1/64 of a bank plus two per-bank image lines. Do not extend this
interpretation to calibration where the divisor may differ.

For BUFSEL let P be the line period, G the main ramp-group count, and T
its capped SLOW table. The implemented main arithmetic is:

```text
ticks = P + sum(T[0:4*G]) + F*T[4*G-1]
F = 255 for Speed2, otherwise 128
bytes = min(floor(ticks/P)*BPL, 8253440)
BUFSEL = ceil(bytes/8192)
```

The register receives the low byte, not a saturated count: 601-dpi
RGB gives software count 269, register byte 13. The arithmetic matches
observed main configurations (e.g. 300-dpi RGB BUFSEL 53 and gray 18;
600-dpi RGB 89). At 1200 RGB, 281 becomes 25. The software unit is 4 Kwords, whereas
the datasheet specifies 16 Kwords for 64-Mbit SDRAM; it is not a demonstrated
physical buffer margin. The datasheet's size units and observed behavior leave
uncertainty about actual buffer-full thresholds and motor backtracking.
Some short calibration comparisons are conditional on unobserved previous
software table contents. Do not infer a safe new memory configuration
from this formula alone.

The host drains raw USB data independently of the frontend; avoiding a
host-induced full buffer is preferable to deliberately exercising the
undetermined hardware backtracking mechanism.

## Calibration and selected areas

The standard sequence comprises five preliminary single-line RGB16 reads,
32 dark rows and 48 illuminated rows. It calibrates the full optical
width even for a selected area. AFE feedback and shading mathematics are
in [Image pipeline](IMAGE_PIPELINE.md#calibration-and-shading).

Successful repeated scans with the same hardware mode and optical profile
can reuse calibration. The backend retains one final AFE/shading result per
handle and attachment, restores it explicitly and checks fresh admission.
Connection/state loss, unsuccessful acquisition or close invalidates reuse.
There is no independent evidence for a universal recalibration timeout.

### Partial-window shading (RE-PARTIAL-01)

<a id="re-partial-01"></a>

The final shading upload must follow the selected physical X origin.
For ordinary record index k, the byte offset is
`4*(k + 2*floor(k/126))`. For a raw window beginning at `raw_x0`, the
first ordinary record is `3*raw_x0` in the full RGB calibration table.
Repack the selected records with fresh gap slots and 512-byte transfer
padding. The dark/intermediate table remains full width. This indexing
is supported by fixed-pattern correlations across independent calibrations,
not byte-identical gains. The final selected window uses SHDAREA.

The main raw width is even. An earlier odd-width physical trial produced
image distortion and another overflowed USB; rounding the raw width before
computing memory, shading and descriptor sizes corrected the observed issue.
The presented width may still be odd. The controller's internal padding
mechanism is not established.

## Safety and recovery

These contracts take precedence over optimizing throughput or attempting
new hardware sequences. The driver uses one exclusive lock and USB claim,
fresh material observations and explicit bounded motion policies. Never
replace a shared lock inode, use an old experimental tool, or substitute
an edited diagnostic record for live-state evidence.

### Admission and referencing

- Recognized cold HOME: initialize at rest and establish the origin through
  the normal LockPosition procedure.
- Recognized warm rested state: verify the complete admission predicate;
  prior origin can be reused only with appropriate process-local provenance.
  Warm E1 alone is not proof of a mechanical origin.
- Eligible recognized cold off-HOME state: one bounded standard recovery,
  followed by verified E1/HOME/idle and ordinary referencing. A second
  unresolved recovery is refused by the process-local recurrence gate.
- Active or unknown state: refuse before material writes. A failed status
  read means UNKNOWN, never zero or motor idle.

LockPosition establishes the optical reference through forward HOME release
and reverse return. The Linux policy uses equal programmed 2400-quarter-step
spans, distinct from ordinary automatic-return parking. Its shallow count-end
case requires the reviewed early release, observed reverse movement, count-end,
HOME timing and restored-state predicates. General count-only homing is not
accepted. Equal commanded spans assume actual symmetric steps; rear mechanical
clearance and lost-step behavior are not independently known.

The separate cold off-HOME recovery uses the observed 31200-quarter-step
sensor-terminated reference envelope, not an unconditional feed distance.
The HOME edge must be corroborated by idle and the checked restored state.
The recurrence gate clears only after successful normal or cancel-rested
completion. The 31200-step envelope is not a generic count-only return.
No rear clearance or failed-sensor behavior is established. Do not reproduce
incidents or deliberately challenge the mechanical limits to qualify routine
changes. The implementations in `lock_position`, `home_recovery*` and
`reference_io` contain the exact checked predicates and deadlines.

### Completion and cancellation

After exact raw completion, the standard worker checks scan completion,
passively verifies HOME and idle, restores the rested control state and
verifies it independently. The USB claim and lock remain held throughout.
Frontend EOF and material rest are separate outcomes.

Cancellation is signaled without touching the motor. During preparation or
calibration, it waits for the known main-image boundary. Early main-image
cancellation is allowed only with a verified supported scan start,
a successful prefix and more than 512 bytes remaining. It uses the
checked outstanding-transfer closure and existing automatic HOME return.
Late requests can complete the ordinary return. No new MOVE or reset is
issued by the cancellation suffix, and an I/O failure cannot enter it.

The reference transfer closure includes a 512-byte tail, USB-core `8D`
closure and a four-byte read; its exact internal electronic effect is
unknown. The backend retains 15-ms and 3-ms pacing at the observed
boundaries, requires successful exact acknowledgements, and bounds
core-close polling to 16 reads while busy bits `0x0C` are set. It then
checks stable HOME/idle before releasing motor phase power and confirms
empty buffer and zero VALIDWORD. A normal return uses two HOME/idle
observations 50 ms apart; cancellation uses three samples 250 ms apart
and further rest checks. Both returns have bounded polling and monotonic
deadlines (30 s, allowing for an in-flight observation).

A failed or short required USB response, persistent busy, missing HOME
or power loss terminates the suffix without further writes or automatic
retry. No such deadline is a physical emergency stop. No safe immediate software
STOP has been established. On an uncertain potentially moving failure,
stop commands and report `UNCERTAIN`; do not automatically retry or
improvise return. If motion is abnormal cut power. Never push the carriage
by hand. Inspect at rest and obtain verified physical recovery when
necessary; never power cycle or start a new process simply to bypass a
recovery refusal. Process death can lose in-memory incident provenance.
A log, successful USB write, HOME bit alone or elapsed timeout cannot
reconcile an unresolved incident.

### Standby and wake

Firmware standby is explicitly armed or disarmed only under the shared
lock, with fresh stationary-state checks. GPIO20/19 correspond to masks `0x08` and `0x04` in `REGA6`; `REGA7=0x8F`
identifies them as outputs. The observed arm clears these bits in order;
disarm sets them. The backend preserves unrelated outputs (including the
600-dpi `0x80` bit), verifies the output mask and stops on failed
acknowledgement/readback. It never substitutes a whole GPIO byte for a
checked change. The reference idle policy uses approximately five minutes
of host delay followed by five minutes of firmware countdown. Exact
electrical semantics and near-expiry races are not fully established. Cold HOME arming
can initialize E1 without lamp or motor activity; cold disarm is a no-op.
A scan from recognized configured idle must verify standby disarm before
motion. Already disarmed is write-free; attachment disappearance during
disarm fails before movement and does not retry on a new attachment.
Do not deliberately acquire at the expiry boundary. The backend does not own an idle timer or automatically initiate
wake/scan through descriptor polling. The frontend owns this policy.

### Physical buttons

Endpoint `0x83` on interface 0 reports a single byte; the observed
high-speed interval is 16 ms.

| Report | SANE read-only sensor |
| --- | --- |
| `0x20` | `button-color` |
| `0x08` | `button-gray` |
| `0x04` | `button-bw` |
| `0x40` | `button-delete` |

Polls are bounded (32 ms) and rate-limited (200 ms), use exclusive ownership,
and are suppressed during acquisition. Stale reports are drained within a
bound after continuity loss; report retention and queue depth are unknown.
The backend never interprets a button as permission to start a scan.
Descriptor-only presence and connection options do not claim USB. Observed
attachment loss/change invalidates cached calibration and button continuity.

## Technical references and remaining limits

- Genesys Logic, *GL845 High Speed USB2.0 2-in-1 Scanner Controller with
  ADF*, rev. 1.02, 20 April 2009. Register definitions, memory, motor and
  timing fields; controller specification, not mechanical validation.
- [SANE Backends 1.4.0](https://gitlab.com/sane-project/backends/-/commit/c7e4b5e35e3d614d2b1181d760a717bfc395a203):
  `scanner_interface_usb.cpp`, `low.cpp`, `gl843.cpp`, `gl846.cpp`,
  `gl846_registers.h` and model tables. The GL845 dispatch uses the GL846
  family; the 4800 interleaved shading layout is closer to the GL843 writer.
- [Analog Devices AD9826 datasheet, Rev. B](https://www.analog.com/media/en/technical-documentation/data-sheets/ad9826.pdf):
  candidate compatible AFE map and gain model.
- Plustek *OpticBook 4800 Scanner User's Guide*, Windows edition (2022),
  optical specification and user operation.

The backend was developed through independent interoperability studies,
observations of USB communication and targeted reference comparisons.
Manufacturer binaries, raw recordings, scanned pages and proprietary
configuration files are not included in this documentation. The useful
facts here are scoped to the supported scanner and current implementation.
Open questions include exact sensor/AFE identity, shading-gap ASIC semantics,
mechanical clearance and failed-HOME behavior, buffer pressure/backtracking,
GPIO electrical behavior and untested attachment identity reuse. These
limits do not justify deliberate destructive fault experiments.
