# Image pipeline — OpticBook 4800

The backend owns acquisition geometry, optical calibration, pixel registration,
resampling and SANE frame presentation. Tone and document enhancement belong to
the frontend. See [Hardware](HARDWARE.md) for controller and motor constraints,
[Architecture](ARCHITECTURE.md) for frame ownership and
[Validation](VALIDATION.md) for the evidence behind these models.

## Raw-frame geometry

`sane/backend/opticbook4800/opticbook4800.{h,cpp}` contains the horizontal
window calculator used by calibration. It derives the raw pixel width from
`(ENDPIXEL - STRPIXEL) * DPISET / DPIHW` only for the observed `DPIHW=1200`,
`DPISET=400/600/1200` combinations, rejecting fractional, empty or out-of-range
windows. This is observed pixel arithmetic, **not** validation that an
arbitrary cropped acquisition is hardware-safe.

The main-frame and output geometry come from `ScanPlan` in
`opticbook4800_scan_plan.h`: exact width × LINCNT × channels, complete source
rows, absolute raw and presented origins, fractional lane/parity lookahead and
presented dimensions. Preset and capture-derived raw budgets remain test
oracles. Plan calculation is pure arithmetic, not hardware authorization.
Binary packing and frontend crop remain separate presentation transforms.

## SANE presentation

The backend acquires the main window covering the selected rectangle. As
complete rows with the required lookahead arrive, `ScanPresentation::advance()`
aligns and reduces Y before X, and `Device` crops and optionally packs them in
the same allocation. The raw, presented and published prefixes advance
monotonically without overwriting future source rows. Span weights are computed
at the absolute output coordinates and translated to the raw window; parity
uses `(raw_x0+x)&1`. A Speed1 window at reduced DPI keeps one additional raw
column on the right unless it reaches the full-width edge, which preserves the
global phase and the last smoothing neighbor. EOF is withheld until the exact
raw acquisition is verified complete, even when all selected pixels are
already available.

| Mode | Hardware acquisition | SANE frame | Pixel value |
| --- | --- | --- | --- |
| `Color` | RGB, lanes registered in place using physical offsets scaled by Y; Speed1 also corrects parity | `RGB`, depth 8 | aligned and reduced R, G, B samples |
| `Gray` | gray (`REG04=0x2A`, `FILTER=G`); Speed1 corrects parity | `GRAY`, depth 8 | aligned/reduced gray samples |
| `Lineart` (black and white) | the same gray acquisition | `GRAY`, depth 1 | bit 1 (black) if gray < `threshold` (manual, default 129), or adaptive local threshold; MSB = leftmost pixel, last byte padded with 0 |

The `resolution` option offers every integer from 100 to 1200 dpi (default
300). Fixed hardware X windows and a dynamic Y above 300 dpi feed a generic
area reducer. The native and preset examples are:

| Resolution | Acquired frame | Host processing | Surface |
| --- | --- | --- | --- |
| 1200 | 10200 × 14093 raw (gray 10200 × 14045) | color lanes 0/+24/+48, parity +4 in both modes, page height retained | 10200 × 14040 |
| 600 | 5100 × 7045 raw (gray 5100 × 7021) | color lanes 0/+12/+24, last line dropped | 5100 × 7020 |
| 300 | 2550 × 3523 raw (gray 2550 × 3511) | color lanes 0/+6/+12, last line dropped | 2550 × 3510 |
| 200 | the 300-dpi frame | as 300 dpi, then a 3→2 reduction | 1700 × 2340 |
| 150 | 1276 × 3523 raw (gray 1276 × 3511) | 2→1 row reduction, area reduction to 1275 columns | 1275 × 1755 |
| 100 | 850 × 3523 raw at DPISET 400 (gray 850 × 3511) | lanes 0/+6/+12, last line dropped, 3→1 row rule | 850 × 1170 |

The full-platen presentation uses 8.5 × 11.7 inches (`page_lines()`). At the
lower resolutions one registered line more than the page is read and dropped;
the 1200-dpi profile drops five trailing rows. Full SANE black-and-white uses
the same gray frame and yields 17,901,000 packed bytes, against 143,208,000
gray output bytes at 1200 dpi.

### Adaptive black-and-white thresholding

The backend uses a single Sauvola method (J. Sauvola and M. Pietikäinen,
*Adaptive document image binarization*, Pattern Recognition 33(2), 2000,
225–236), with a square odd window near 3 mm, k = 0.20, R = 128, an inclusive
dark floor of 53 and nearest-edge replication. The input is the cropped gray8
image **after** alignment and reduction; no sample from outside the requested
rectangle participates. No proprietary threshold algorithm is included.

For output dpi d, W = max(3, round(3*d/25.4)), rounded up to odd if even;
100/150/200/300/600/1200 dpi use 13/19/25/35/71/143 pixels. A sample is black
when it is <= 53 or <= m * (1 + 0.20 * (s/128 - 1)), where m and s are the
population mean and standard deviation over the W² samples. Near the boundary
the comparison is redone with exact integer moments, so equality is exact; the
derivation is in `opticbook4800_adaptive_threshold.h`. Manual black-and-white
stays strictly gray < threshold, with neither the adaptive floor nor tonal
correction.

The ~3 mm window and the dark floor are a practical policy chosen on real book
pages (see [Validation](VALIDATION.md#adaptive-thresholding)), not an optimized
universal threshold. Use Gray for complex illustrations or for text that a
binary threshold cannot represent well. The adaptive mode can also reveal small
paper marks; no automatic speck removal is applied.

`AdaptiveThreshold` copies cropped rows into a W-row ring, subtracting outgoing
rows before overwriting them. Vertical column accumulators and horizontal
rolling sums of gray and gray squared bound the storage to width*(W+8) payload
bytes. The center row is retained until packing; only consumed source rows can
be overwritten. The bottom is flushed by repeating the last real row, without
allocating another frame. `Device::run` publishes the number of *packed* rows,
not of received gray rows. The first binary row requires radius+1 gray rows (or
the final crop flush for a shorter crop); EOF still requires verified raw
completion. Cancellation is checked between rows. The ring is reserved before
scanner admission and is owned by one worker for one scan.

## Registration and resampling

Raw main-image samples are already shaded by the ASIC and the hardware gamma
LUT is nearly linear: do not apply software shading a second time. The
main-image descriptor declares exactly width × LINCNT × channels; other reads,
including a four-byte gamma-area read, are not part of that raster.

The RGB lane displacements in the main raster are proportional to the native Y
density, and green-filtered gray corroborates the green phase. At 1200 native Y
the displacements are R=0, G=24 and B=48 rows; at lower Y the general offsets
are `0`, `24*Y/1200`, `48*Y/1200`. For a fractional offset the presenter uses a
single linear interpolation.

Speed1 also has a staggered CCD phase: odd absolute columns use an extra
`4*Y/1200` rows relative to even columns. This matters in gray as well as RGB.
At an arbitrary DPI the physical fractional model avoids empirical per-channel
offsets.

The output grid covers complete pixels in the requested rectangle. Registration
uses the necessary source margins; the area reducer uses rational span weights
at the absolute page phase. Y is reduced first, then X, flooring each pass. At
100 dpi this includes the floor-mean of three raw rows, at 150 dpi the
floor-mean of two. At 200 dpi the 3:2 reduction is `floor((2*a+b)/3)`,
`floor((b+2*c)/3)`. At reduced Speed1 X, the adjacent floor-average is applied
before the area reduction, retaining the right-hand neighbor where available.
At native 1200 dpi no such smoothing is applied.

### Selected-area geometry

The immutable plan acquires a window covering every contributing source pixel,
including fractional lane lookahead, CCD parity and smoothing. The horizontal
width is even in raw pixels; the output width may be odd. The absolute X phase
and absolute sampling spans are preserved, rather than restarting registration
at the selected window. Full-width optical calibration is followed by the final
selected shading subwindow (see
[Partial-window shading](HARDWARE.md#partial-window-shading)).

Linux uses fixed optical windows and floors complete output pixels (for
example 5108 × 7031 at 601 dpi, full platen). Other software can round output
dimensions differently.

The normal full-page raw budget is 26,950,950 bytes for RGB at 300 dpi and
8,953,050 bytes for Gray. RGB at 1200 dpi requires 431,245,800 raw bytes and
its final output is 429,624,000 bytes; the Gray 1200 output is 143,208,000
bytes. Cropping reduces the actual transfer, not just the returned image. The
receiver and the presenter check the planned sizes independently.

## Calibration and shading

### AFE feedback

The CCD calibration uses five single-line RGB16 reads before the dark and white
frames. Samples are little-endian; lane indices correspond to AFE gain
addresses 2–4 and offset addresses 5–7. The register format is compatible with
9-bit sign/magnitude offsets. The actual AFE model and the external readback
semantics remain unverified.

The offset feedback estimates a black-level slope from two readings at known
offset codes. With sums L and H of the optical-black samples at codes 128 and
255, respectively, the zero-level estimate is `ceil(128 - L*127/(H-L))`. Gain
is chosen from the compatible AFE model using an illuminated moving-average
statistic. A second pair at the chosen gain updates the offset. Dark and white
compensation use the measured slope. `opticbook4800_afe_feedback.*` contains
the checked, profile-specific logic and `opticbook4800_afe_gain.*` implements
the gain conversion.

A non-increasing black response and an unlit line are errors; out-of-range
values are clamped and flagged. The policy was fitted on reference sequences
and checked at later speed families; it does not uniquely prove the gain
statistic and is not universal tuning.

### Dark and white shading equations

Calibration always covers the full optical width with three 16-bit lanes. After
AFE feedback:

1. Acquire 32 dark lines with illumination off. For each lane at each pixel,
   sort the 32 samples and floor the mean of ranks `[8:24]` (zero-based, end
   exclusive). Call this D.
2. Upload the intermediate table with ordinary records `(D, 0x2000)`.
3. Acquire 48 illuminated lines with shading enabled. For each lane, sort the
   samples and floor the mean of ranks `[24:40]`. Call this W.
4. The final ordinary record contains `(D, floor(target[lane]*0x2000/W))`. The
   observed lane targets are `0x12000`, `0x12600`, `0x12F00`.

The bright measurements already include the dark correction; subtracting D
again gives a wrong table. Valid-range and degenerate-reference handling are
enforced in the shading code rather than relying on the equation alone.

The factorization of the gain numerator by `0x2000` is corroborated by the
reference comparisons but not uniquely proven, and neither is the ASIC's
internal arithmetic. The table layout, including the 126/2 record structure and
partial-window repacking, is described in
[Hardware](HARDWARE.md#shading-table-format).

## Host presentation versus tone processing

The backend does not imitate the automatic levels, gamma or spatial filtering
of the manufacturer's application. Its output is calibrated, aligned and
resampled; applications may apply their own tonal adjustments. Color
differences between applications can come from crop-dependent automatic levels
rather than from CCD registration. Absolute reflectance and every vendor image
setting have not been independently characterized. Use Gray instead of Lineart
where the desired document detail cannot be represented reliably by a binary
threshold.
