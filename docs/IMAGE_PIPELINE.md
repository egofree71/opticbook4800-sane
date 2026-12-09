# Image pipeline — OpticBook 4800

The backend owns acquisition geometry, optical calibration, pixel registration,
resampling and SANE frame presentation. Tone and document enhancement belong
to the frontend. See [Hardware](HARDWARE.md) for controller and motor constraints
and [Architecture](ARCHITECTURE.md) for frame ownership.

## Raw-frame geometry

`sane/backend/opticbook4800/opticbook4800.{h,cpp}` contains the horizontal
window calculator used by calibration. It derives the raw
pixel width from `(ENDPIXEL - STRPIXEL) * DPISET / DPIHW` only for the
observed `DPIHW=1200`, `DPISET=400/600/1200` combinations, rejecting
fractional, empty or out-of-range windows. This is observed pixel arithmetic,
**not** validation that an arbitrary cropped acquisition is hardware-safe.

The main-frame and output geometry instead come from `ScanPlan` in
`opticbook4800_scan_plan.h`: exact width × LINCNT × channels, complete
source rows, absolute raw and presented origins, fractional lane/parity
lookahead and presented dimensions.
The former native-only parallel frame-layout helper is removed; preset
and capture-derived raw budgets remain test oracles. Plan calculation is
pure arithmetic, not hardware authorization. Binary packing and frontend
crop remain separate presentation transforms.

## Current SANE presentation

The standalone SANE backend acquires the main window covering the selected
rectangle. As complete rows
with required lookahead arrive, `ScanPresentation::advance()` aligns and
reduces Y before X, and `Device` crops and optionally packs them in the
same allocation. The raw, presented and published prefixes advance
monotonically without overwriting future source rows. Span weights are
computed at the absolute output coordinates and translated to the raw
window; parity uses `(raw_x0+x)&1`. A Speed1 window at reduced DPI keeps one
additional raw column on the right unless it reaches the full-width edge.
This preserves the global phase and the last smoothing neighbor. The
presenter publishes its extent to Device, which packs the selected gray
rows for manual or adaptive B&W. The adaptive replicated window continues
to use the selected rectangle, not its hardware margins. EOF is withheld
until verified exact raw acquisition completion, even when all selected
pixels are already available:

| Mode | Hardware acquisition | SANE frame | Pixel value |
| --- | --- | --- | --- |
| `Color` | RGB, lanes registered in place using physical offsets scaled by Y; Speed1 also corrects parity | `RGB`, depth 8 | aligned and reduced R, G, B samples |
| `Gray` | gray (`REG04=0x2A`, `FILTER=G`); Speed1 corrects parity | `GRAY`, depth 8 | aligned/reduced gray samples |
| `Lineart` (black and white) | the same gray acquisition | `GRAY`, depth 1 | bit 1 (black) if gray < `threshold` (manual default), or adaptive local threshold; MSB = leftmost pixel, last byte padded with 0 |

The SANE option `resolution` offers every integer from 100 to 1200 dpi
(default 300). Fixed hardware X windows and dynamic Y above 300 dpi
feed a generic area reducer; representative physical requests passed on
28 November 2026. These are the native/preset examples:

| Resolution | Acquired frame | Host processing | Surface |
| --- | --- | --- | --- |
| 1200 | 10200 × 14093 raw (observed gray 10200 × 14045) | color lanes 0/+24/+48, parity +4 in both modes, page height retained | 10200 × 14040 |
| 600 | 5100 × 7045 raw (gray 5100 × 7021) | color lanes 0/+12/+24, last line dropped | 5100 × 7020 |
| 300 | 2550 × 3523 raw (gray 2550 × 3511) | color lanes 0/+6/+12, last line dropped | 2550 × 3510 |
| 200 | the 300-dpi frame | as 300 dpi, then the Windows 3→2 reduction | 1700 × 2340 |
| 150 | 1276 × 3523 raw (gray 1276 × 3511) | 2→1 row reduction, area reduction to 1275 columns | 1275 × 1755 |
| 100 | 850 × 3523 raw at DPISET 400 (gray 850 × 3511) | lanes 0/+6/+12, last line dropped, Windows row rule 3→1 | 850 × 1170 |

The full-platen presentation uses 8.5 × 11.7 inches (`page_lines()`).
At the lower resolutions Windows reads one registered line more than
the page and drops it; Linux does the same. The 1200-dpi
profile drops five trailing rows. Full-platen RGB USB and PNG establish
this policy, and the gray capture confirms the same registered raw height;
it contains no PNG for a direct gray presentation comparison
(see [Hardware](HARDWARE.md)).
Full SANE B&W uses the same gray frame, yielding 17,901,000 packed bytes
versus the 143,208,000 gray output bytes. On 26 November 2026 the owner
confirmed good visual quality of full-platen 1200-dpi RGB, Gray and B&W
PNGs, each with the expected dimensions and bit depth; no independent
pixel-by-pixel comparison was performed.

### Adaptive Black & White thresholding

The backend uses a single Sauvola
method (J. Sauvola and M. Pietikäinen, *Adaptive document image binarization*,
Pattern Recognition 33(2), 2000, 225–236), with a square odd window near
3 mm, k=0.20, R=128, an inclusive dark floor of 53 and nearest-edge
replication. The input is the cropped gray8 image **after** alignment and
reduction. No samples from outside the requested rectangle participate.

For output dpi d, W = max(3, round(3*d/25.4)), rounded up to odd if even;
100/150/200/300/600/1200 dpi use 13/19/25/35/71/143 pixels. Over W² samples,
use the population mean m and standard deviation s; black when the gray
sample is <= 53 or <= m * (1 + 0.20 * (s/128 - 1)). The variance is clamped
to zero. When the double-precision threshold is within 1e-9 of the
sample, resolve the comparison using exact integer moments. For
N = W², sum S, square sum Q and A = 640*N²*g - 512*N*S, the sample is
black if A <= 0 or (for positive A) A² <= S²*(N*Q-S²).
The latter comparison uses unsigned 128-bit integers, which fit all
supported windows and preserve inclusive equality without rounding
even for irrational thresholds. Manual B&W remains strictly
gray < threshold, with neither adaptive floor nor tonal correction.

Six real 300-dpi book pages and two 600-dpi pages supported the choice:
~3 mm preserved thick, pale characters better than smaller windows;
larger windows offered little additional improvement and thickened
ordinary text. The dark floor avoids erosion of uniform dark backing.
This is a practical first-release policy, not an optimized universal
threshold: no ground truth, OCR or exhaustive glyph evaluation; use Gray
for complex illustrations or text poorly represented by this corpus.
No proprietary threshold algorithm is included.

`AdaptiveThreshold` copies cropped rows into a W-row ring, subtracting
outgoing rows before overwriting them. Vertical column accumulators and
horizontal rolling sums of gray and gray squared bound storage to
width*(W+8) payload bytes. The center row is retained until packing;
only consumed source rows can be overwritten. The bottom is flushed
by repeating the last real row, without allocating another frame.
`Device::run` publishes the number of *packed* rows, not received gray
rows. The first binary row requires radius+1 gray rows (or final crop
flush for a shorter crop); EOF still requires verified raw completion.
Cancellation is checked between rows. The ring is reserved before
scanner admission and is owned by one worker for one scan.

The independent direct-window oracle and conformance comparisons are
offline tests. Subsequent physical validation of adaptive thresholding
passed on 2 December 2026 at 300/600 dpi, including cancellation/restart and
owner-confirmed XSane preview/crop. The gray title in the tested book page
was better preserved than with manual threshold 129, with a comparable
appearance at both resolutions. The adaptive mode can also reveal small
paper marks; no automatic speck removal is applied. Adaptive 1200 dpi was subsequently exercised in the comparative qualification; this is not exhaustive glyph or fault validation. See [physical results and limits](DEVELOPMENT.md#validation-and-limitations).

## Registration and resampling

Raw main-image samples are already shaded by the ASIC; the hardware gamma
LUT is nearly linear. Do not apply software shading a second time. The
main-image descriptor declares exactly width × LINCNT × channels; other
reads, including a four-byte gamma-area read, are not part of that raster.

The measured RGB lane displacements in the main raster are proportional
to native Y density. Green-filtered gray corroborates the green phase.
At 1200 native Y the displacements are R=0, G=24 and B=48 rows; at lower
Y the general offsets are `0`, `24*Y/1200`, `48*Y/1200`.
For a fractional offset the presenter uses a single linear interpolation.

Speed1 also has a staggered CCD phase: odd absolute columns use an extra
`4*Y/1200` rows relative to even columns. This matters in gray as well as
RGB. The relative native Y=1200 offsets were supported by complete raw
reference rasters and spatial correlations. At arbitrary DPI the physical
fractional model avoids empirical per-channel offsets.

The output grid covers complete pixels in the requested rectangle.
Registration uses the necessary source margins; the area reducer uses
rational span weights at the absolute page phase. First reduce Y, then X,
flooring each pass. At 100 dpi this includes the floor-mean of three raw
rows, at 150 dpi the floor-mean of two. At 200 dpi the 3:2 reduction is
`floor((2*a+b)/3)`, `floor((b+2*c)/3)`. At reduced Speed1 X, use the
adjacent floor-average before area reduction, retaining the right-hand
neighbor where available. At native 1200 dpi no such smoothing is applied.

### Selected-area geometry

The immutable plan acquires a window covering every contributing source
pixel, including fractional lane lookahead, CCD parity and smoothing.
Horizontal width is even in raw pixels; output width may be odd. The
absolute X phase and absolute sampling spans are preserved, rather than
restarting registration at the selected window. Full-width optical
calibration is followed by the final selected shading subwindow (see
[RE-PARTIAL-01](HARDWARE.md#partial-window-shading-re-partial-01)).

The normal full-page raw budget for RGB300 is 26,950,950 bytes and for
Gray300 is 8,953,050 bytes. RGB1200 requires 431,245,800 raw bytes;
its final output is 429,624,000 bytes. The final Gray1200 output is
143,208,000 bytes. Cropping reduces the actual transfer, not just the
returned image. The receiver and presenter check the planned sizes
independently.

### Custom-resolution evidence

Five complete reference acquisitions supported fixed horizontal optical
families and a dynamic native Y density (125 gray, 400/450 RGB, 601 RGB,
900 gray). Exact common-extent comparisons at four resolutions corroborated
the area-reduction and registration model after separate reference tone
processing. The 601-dpi comparison was not pixel-identical; the physical
fractional model nevertheless gave subpixel residual registration errors.
The reference software can round output dimensions differently. Linux uses
fixed optical windows and floors complete output pixels (e.g. 5108 × 7031
at 601 dpi full platen). No proprietary tone/filter code is needed for the
backend's geometric transform.

## Calibration and shading

### AFE feedback

The CCD calibration uses five single-line RGB16 reads before the dark and
white frames. Samples are little-endian; lane indices correspond to AFE
gain addresses 2–4 and offset addresses 5–7. The register format is
compatible with 9-bit sign/magnitude offsets. The actual AFE model and
external readback semantics remain unverified.

The offset feedback estimates a black-level slope from two readings at
known offset codes. With sums L and H of the optical-black samples at codes
128 and 255, respectively, the zero-level estimate is
`ceil(128 - L*127/(H-L))`. Gain is chosen from the compatible AFE model using
an illuminated moving-average statistic. A second pair at the chosen gain
updates the offset. Dark and white compensation use the measured slope.
`opticbook4800_afe_feedback.*` contains the checked profile-specific logic;
`opticbook4800_afe_gain.*` implements gain conversion.

The original 300-dpi fit reproduced all 33 feedback words in one complete
reference sequence. Later speed-family comparisons and physical calibration
support the implemented policy, but do not uniquely prove the gain statistic
or establish universal tuning. Non-increasing black response and an unlit
line are errors; out-of-range values are clamped and flagged. Nine unclipped
reference gain ratios agreed with the candidate PGA model within 1.6%.

### Dark and white shading equations

Calibration always covers the full optical width with three 16-bit lanes.
After AFE feedback:

1. Acquire 32 dark lines with illumination off. For each lane at each
   pixel, sort the 32 samples and floor the mean of ranks `[8:24]`
   (zero-based, end exclusive). Call this D.
2. Upload the intermediate table with ordinary records `(D, 0x2000)`.
3. Acquire 48 illuminated lines with shading enabled. For each lane,
   sort the samples and floor the mean of ranks `[24:40]`. Call this W.
4. The final ordinary record contains `(D, floor(target[lane]*0x2000/W))`.
   The observed lane targets are `0x12000`, `0x12600`, `0x12F00`.

The bright measurements already include the dark correction. Subtracting D
again gives the wrong table. Valid range and degenerate-reference handling
are enforced in the shading code rather than relying on the equation alone.

The factorization of the gain numerator by `0x2000` is corroborated by the
reference comparisons, but capture data do not uniquely prove every factor
or the ASIC's internal arithmetic. An independent offline comparison of
16 complete calibration pairs at 150/300/600 dpi and two further full-page
1200-dpi pairs reproduced the observed upload contents, including the
exceptional positions and padding. This validates host table reconstruction
for the observed settings, not all sensor responses or mechanical behavior.

### Interleaved layout

The 4800 uses interleaved four-byte little-endian records, with **126 ordinary
records and two exceptional records per 512-byte block**. This resembles the
504-byte-copy/8-byte-skip layout in SANE's GL843 writer, not the standard
GL846-family planar writer.

For ordinary index k (across all three lanes), the record starts at
`4*(k + 2*floor(k/126))`. A complete 126-record group is followed by its two exceptional records
even when it is the final group. Exceptional positions are not extra image pixels.
Observed in-range gap slots contain a reference/zero pattern; out-of-range
residual positions in reference uploads contain samples from the final
calibration line. Their controller semantics are unknown. The checked
writer in `opticbook4800_shading.*` preserves the implemented layout;
transport padding is separate from the exact useful descriptor length.

For partial scans the final ordinary records are selected starting at
`3*raw_x0` from the full calibration, repacked with gaps and transfer padding.
The cached result and intermediate dark table remain full width. A full-width
successful calibration is reusable only with compatible hardware mode,
optical profile, attachment and fresh admission.

## Host presentation versus tone processing

The backend does not attempt to imitate the Windows frontend's automatic
levels, gamma or spatial filtering. Its output is calibrated, aligned and
resampled; applications may apply their own tonal adjustments. Comparative
color differences can result from crop-dependent automatic levels rather
than CCD registration. Absolute reflectance and every vendor image setting
have not been independently characterized. Use Gray instead of Lineart
where the desired document detail cannot be represented reliably by a
binary threshold.
