# Hardware and protocol — OpticBook 4800

This document describes the hardware facts needed to understand and maintain
the backend: the GL845 USB protocol, motor and memory arithmetic, calibration
data formats and the physical buttons. The safety and recovery policy is in
[Safety](SAFETY.md); component ownership is in [Architecture](ARCHITECTURE.md);
validation scope is in [Validation](VALIDATION.md).

The facts rest on four different kinds of evidence: published controller
specifications, observed USB transactions (including captures of the Windows
driver), arithmetic reconstructed from the manufacturer's driver, and Linux
physical results. A mathematical match or an acknowledged USB transfer is never
proof of mechanical behavior. The equations and register descriptions below
explain the production code; they are **not** manual register-programming or
motor-replay procedures.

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
SANE 1.4.0 uses `0x2A` (30 MHz) for the 3800. Neither a shared ASIC family nor
matching USB register names establishes hardware compatibility.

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
  two bytes, the register and the expected marker `0x55`.

`0x8C` is used for clock-index/value controls. ASIC registers `0x51`,
`0x3A[0]` and `0x3B` encode an indirect 9-bit AFE write. AFE reads use
`0x50`, `0x46[0]` and `0x47`; `REG41.FEBUSY` indicates access busy. The
semantics of the external latch and readback are not established.

The backend uses monotonic 100 µs pacing after every control-IN, including
failed reads. Observed control-IN gaps were at least 106.8 µs; earlier, shorter
gaps coincided with STALLs (causality not established). Failed or ambiguous
transfers never trigger an automatic write retry.

The AHB control request uses `bRequest=0x04`, `wValue=0x0082` and an
eight-byte little-endian descriptor (32-bit address followed by 32-bit
length). The index distinguishes ordinary/calibration reads (0), uploads (1)
and main-image reads (8). The USB-core request `0x0C` is separate from ASIC
register access; core index `0x20` supplies the acknowledgement marker and
index `0x18` the transfer status. Uploads can report `0x0A` before `0x02`;
bounded status polling does not retransmit the payload. The runtime uses
64 KiB bulk-IN requests at all resolutions (not a USB or ASIC limit).

AHB descriptors specify address and logical length separately from the bulk
payload. Uploads can have block-aligned padding; positive short reads advance
only by the actual returned length. An unsuccessful, malformed, zero-length or
incomplete required transfer is not a successful stage.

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

Slots 0/1 contain identical 1024-word tables; slot 2 contains their first 256
words. Slots 3/4 matched each other in all 21 observed paired uploads. The
addresses alone do not establish movement direction.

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
| `A6`, `A7` | GPIO outputs used by firmware standby (see [Safety](SAFETY.md#standby-and-wake)). |
| `42..45` | `VALIDWORD` occupancy indication; interpretation is conditional on selected banks. |

The cold E1 profile performs model-specific controller setup. The refresh
initialization includes disabling/enabling SDRAM, `REGA2.RFHSET` and a 100-ms
wait. The driver verifies the resulting state before any movement.

CCD timing changes by speed family. In complete 150/300/600-dpi observations,
`REG16..19` differ between initialization and scan timing. Zeroes in
`REG10..15` do not establish an absence of CCD exposure. The implementation
retains profile-specific timing rather than applying generic CCD defaults.

## Motor arithmetic and scan planning

The motor code (`opticbook4800_motor_tables.*`, `opticbook4800_scan_plan.h`)
contains pure, tested calculations separate from movement authorization. A
motor table represents periods, not positions or measured speeds.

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

For SLOW, the tail from the first period at or below the specified cap is set
to that cap; if none crosses, the final word is replaced. The production cap
range is 437–11000. Preserve the truncation of the rate before the reciprocal
division. The output words are little-endian 16-bit.

An offline reconstruction reproduces all 69 observed 300-dpi curve transfers
(63,744 words) without difference, and the HOME family matches the observed
recovery table. The underlying scale is not an independently measured physical
clock, so these comparisons support the numerical model, not arbitrary
movement safety.

### Feed count encoding

`FEEDL` is a residual, not the total travel. For the supported `REG9D=0x04`
selector there are eight quarter-steps per ramp group across both ramps. With
the production planner's supported positive counts:

```text
n = min(floor(S/8), 255)
REG6A = n
FEEDL = S - 8*n
```

The residual must be nonzero and fit 20 bits; the pure feed encoder also limits
S to 32000, with stricter profile-specific bounds in the scan plan. The general
group factor is `2 * (1 << ((REG9D >> 1) & 7))`, but other selectors are not
supported. For example, a 2400-quarter-step span gives 255 groups and 360
residual steps. Changing FEEDL alone with stale ramp groups changes the travel.
Readback corroborates the encoded fields, not the actual carriage position or a
guarantee against lost steps.

## Custom resolutions

Let R be the requested integer dpi. X is the smallest supported optical profile
not below R (100/150/300/600/1200), and Y = max(300, R). The native horizontal
widths are 850/1276/2550/5100/10200 pixels. Calibration uses the fixed optical
profile; the main acquisition uses the dynamic Y.

| Speed family | Line period | LINESEL |
| --- | ---: | --- |
| Speed4 (X ≤ 300) | 3500 | 0 |
| Speed2 (X = 600) | 5500 | 0 |
| Speed1 (X = 1200) | 11000 | 1 in RGB; otherwise 0 |

The calculated main cap is `floor(period*(LINESEL+1)*Y/2400)`; main STEPNO is
`floor(first plateau index/4)+1`. For full-page acquisition, calibrated
positioning uses `706` (RGB) or `754` (gray), subtracting four times both
bright and main STEPNO. Direct positioning after calibration reuse uses `3100`
(RGB) or `3148` (gray), subtracting four times main STEPNO. These are
model-specific quarter-step arithmetic, not independently measured absolute
positions. Selected-area plans add the bounded origin shift.

Linux full-page LINCNT is `floor(11.7*Y)` plus `ceil(48*Y/1200)` for RGB, plus
one guard row (five in Speed1, including parity lookahead). Other software may
round the page and lane offsets differently. The immutable plan checks source
coverage, feed limits, memory fields and the exact byte budget. A
mathematically valid plan is not a live admission.

## SDRAM and flow control

The observed main scan partitions SDRAM into six 665-Kword banks in RGB, or two
1996-Kword banks in gray (addresses repeated across color bank fields). Bank
monitoring uses `F8=05` for RGB and `F8=23` for gray.

For image bytes per line `BPL`, the main-image formula implemented by
`detail::main_memory_layout` is:

```text
MAXWD = 4*W - 1 + floor(BPL/(4*d))
W = 665 (RGB) or 1996 (gray)
d = 6 (RGB) or 2 (gray)
```

The controller describes MAXWD in units of four 16-bit words of free space. In
the main modes the threshold corresponds approximately to 1/64 of a bank plus
two per-bank image lines. Do not extend this interpretation to calibration,
where the divisor may differ.

For BUFSEL let P be the line period, G the main ramp-group count and T its
capped SLOW table. The implemented main arithmetic is:

```text
ticks = P + sum(T[0:4*G]) + F*T[4*G-1]
F = 255 for Speed2, otherwise 128
bytes = min(floor(ticks/P)*BPL, 8253440)
BUFSEL = ceil(bytes/8192)
```

The register receives the low byte, not a saturated count: 601-dpi RGB gives a
software count of 269 and a register byte of 13. The arithmetic matches the
observed main configurations (for example 300-dpi RGB BUFSEL 53 and gray 18;
600-dpi RGB 89). At 1200 RGB, 281 becomes 25. The software unit is 4 Kwords,
whereas the datasheet specifies 16 Kwords for 64-Mbit SDRAM, so it is not a
demonstrated physical buffer margin. The actual buffer-full thresholds and the
motor backtracking mechanism remain uncertain. Do not infer a safe new memory
configuration from this formula alone.

The host drains raw USB data independently of the frontend. Avoiding a
host-induced full buffer is preferable to deliberately exercising the
undetermined hardware backtracking mechanism.

## Calibration and selected areas

The standard sequence comprises five preliminary single-line RGB16 reads, 32
dark rows and 48 illuminated rows. It calibrates the full optical width, even
for a selected area. AFE feedback and shading mathematics are in
[Image pipeline](IMAGE_PIPELINE.md#calibration-and-shading).

Successive scans with the same hardware mode and optical profile can reuse the
calibration. The backend retains one final AFE/shading result per handle and
attachment, restores it explicitly and checks a fresh admission. Connection or
state loss, an unsuccessful acquisition or a close invalidates the reuse. There
is no evidence for a universal recalibration timeout. A completed calibration
whose only AFE limit is an unreachable gain target remains eligible for reuse:
its shading table was measured at the selected gain. Saturation at minimum gain
or any out-of-range offset still prevents caching. All existing admission and
invalidation rules apply.

### Shading table format

The 4800 uses interleaved four-byte little-endian records, with **126 ordinary
records and two exceptional records per 512-byte block**. This resembles the
504-byte-copy/8-byte-skip layout of SANE's GL843 writer, not the planar writer
of the GL846 family.

For ordinary index k (across all three lanes) the record starts at
`4*(k + 2*floor(k/126))`. A complete 126-record group is followed by its two
exceptional records even when it is the final group. Exceptional positions are
not extra image pixels. In-range gap slots contain a reference/zero pattern,
and out-of-range residual positions contain samples from the final calibration
line; their controller semantics are unknown. The checked writer in
`opticbook4800_shading.*` preserves this layout. Transport padding is separate
from the exact useful descriptor length.

### Partial-window shading

The final shading upload must follow the selected physical X origin. For a raw
window beginning at `raw_x0`, the first ordinary record is `3*raw_x0` in the
full RGB calibration table. The selected records are repacked with fresh gap
slots and 512-byte transfer padding. The dark/intermediate table and the cached
result remain full width. This indexing is supported by fixed-pattern
correlations across independent calibrations, not by byte-identical gains. The
final selected window uses SHDAREA.

The main raw width is even. An odd-width trial produced image distortion and
another overflowed USB; rounding the raw width before computing memory, shading
and descriptor sizes corrected both. The presented width may still be odd. The
controller's internal padding mechanism is not established.

## Physical buttons

Endpoint `0x83` on interface 0 reports a single byte; the observed high-speed
interval is 16 ms.

| Report | SANE read-only sensor |
| --- | --- |
| `0x20` | `button-color` |
| `0x08` | `button-gray` |
| `0x04` | `button-bw` |
| `0x40` | `button-delete` |

Polls are bounded (32 ms) and rate-limited (200 ms), use exclusive ownership
and are suppressed during acquisition. Stale reports are drained within a bound
after continuity loss; report retention and queue depth are unknown. The
backend never interprets a button as permission to start a scan. Descriptor-only
presence and connection options do not claim USB. An observed attachment loss
or change invalidates cached calibration and button continuity.

## Technical references and open questions

- Genesys Logic, *GL845 High Speed USB2.0 2-in-1 Scanner Controller with ADF*,
  rev. 1.02, 20 April 2009: register definitions, memory, motor and timing
  fields. A controller specification, not a mechanical validation.
- [SANE Backends 1.4.0](https://gitlab.com/sane-project/backends/-/commit/c7e4b5e35e3d614d2b1181d760a717bfc395a203):
  `scanner_interface_usb.cpp`, `low.cpp`, `gl843.cpp`, `gl846.cpp`,
  `gl846_registers.h` and the model tables. The GL845 dispatch uses the GL846
  family; the 4800 interleaved shading layout is closer to the GL843 writer.
- [Analog Devices AD9826 datasheet, Rev. B](https://www.analog.com/media/en/technical-documentation/data-sheets/ad9826.pdf):
  candidate compatible AFE map and gain model.
- Plustek *OpticBook 4800 Scanner User's Guide* (2022): optical specification
  and user operation.

The backend was developed through independent interoperability studies,
observations of Windows USB communication and targeted Linux comparisons; see
[Licensing](LICENSING.md) for what is and is not distributed.

Open hardware questions: the exact sensor/AFE identity, the shading-gap ASIC
semantics and the controller's internal padding. The mechanical and standby
questions are listed in [Safety](SAFETY.md#known-limits).
