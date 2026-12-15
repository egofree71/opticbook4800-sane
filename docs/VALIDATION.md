# Validation — OpticBook 4800

This document summarizes what has been verified, how, and where the evidence
stops. Physical results concern **one** OpticBook 4800 specimen under Linux.
Offline tests protect software contracts (arithmetic, ordering, failure
handling, SANE lifecycle); they establish neither mechanical safety nor
physical image quality. See [Safety](SAFETY.md) for the rules that follow from
the limits below.

## Physical results

| Capability | Result | Limits |
| --- | --- | --- |
| Normal scans | All twelve mode/preset combinations at 100/200/300/600 dpi; the three 1200-dpi modes visually checked at 10200 × 14040. | No pixel-by-pixel comparison of absolute accuracy. |
| Recovery and referencing | Two stationary off-HOME cold recoveries followed by full transfers; shallow bounded-count referencing and warm admission exercised. | Failed-sensor and near-edge behavior not established. |
| Custom resolutions | Representative 22-request campaigns: warm profile changes, early cancel/restart of 301 and 601 dpi RGB, dimensions and byte budgets, mixed-tone odd-width Lineart. | Absolute scale not independently measured. |
| Progressive delivery | Representative scans and mid-image cancellation in SANE clients; a restart log reported 37 successes and five cancellations, all 42 reaching rest. | |
| Adaptive thresholding | Manual and adaptive at 300 dpi, adaptive at 600 and 1200 dpi, cancel/restart, XSane preview and crop. | No exhaustive glyph or OCR evaluation. |
| Selected area | Even-width raw correction and representative selected-area acquisitions. | Not every crop placement or fault path. |
| Standby | Stationary disarm and fresh countdown, expiry and wake, cold HOME arming without movement, ordinary acquisition and re-arming. | Not every wake button; near-expiry races not tested. |
| Buttons | The four sensors exercised through a polling frontend. | Report retention and queue depth unknown. |
| Client compatibility | Book Scan and XSane smoke checks: three GOOD / `SCAN_RESTED` cycles, including binary mode. | Exact threshold settings and appearance cannot be inferred from the logs. |

### Real-world book digitization

The maintainer digitized a complete 428-page book using the Linux backend
and Book Scan, without encountering any operational issues. This practical
end-to-end use complements the targeted physical tests; it was not a
controlled endurance campaign.

### AFE-limit maintenance (14 December 2026)

A locally installed DEB containing runtime revision
`opticbook4800-scan 2026-12-14 afe-limits` was exercised on Linux Mint 22.3
with Book Scan: a Color 100-dpi preview, three selected-area Color 300-dpi
scans, and one Gray 300-dpi scan. All five reported `GOOD` and `SCAN_RESTED`,
without warnings or errors. Calibration was performed for the preview,
first Color 300-dpi scan and Gray scan, and reused for the second and third
Color 300-dpi scans. No AFE limit was reported. The three Color 300-dpi
acquisitions took 9.446, 7.568 and 7.556 seconds respectively (1.884 seconds
saved on average by reuse). The measured white peaks and gain codes were
consistent with the earlier reference. This is log-based evidence of the
normal path, not a pixel-level image comparison or validation of the final
reference package bytes. Physical reuse with a gain ceiling remains to be
checked on an affected scanner, including image quality over a long session.

## Comparison with the manufacturer's Windows software

A comparative campaign on one scanner covered 76 acquisition outcomes: 72
images and four planned cancellations, with matching nominal settings and
representative full and partial geometry. An independent review found no
necessary backend or frontend correction.

- Crop-dependent automatic levels in the manufacturer's application accounted
  for most of the color differences in an offline model. Its raw pixels before
  presentation were not available.
- The largest paired main-transfer time difference was 15.726 ms. For the 21
  pairs where both sides calibrated, the median calibration-span difference was
  +0.388 s and the median preparation difference +0.829 s. The two pairs
  without new calibration reads differed by +0.403 s.
- These are measured phase times, not user-interface latency, and not a claim
  of identical raw USB payloads. Absolute color and geometry accuracy remain
  outside the demonstrated evidence.

## Adaptive thresholding

Six real 300-dpi book pages and two 600-dpi pages supported the choice of a
~3 mm window: it preserved thick, pale characters better than smaller windows,
while larger windows added little and thickened ordinary text. The dark floor
avoids erosion of uniform dark backing. On the tested page the gray title was
better preserved than with manual threshold 129, with a comparable appearance
at both resolutions. There was no ground truth, OCR measurement or exhaustive
glyph evaluation, so this is a practical first-release policy.

## Geometry, calibration and protocol models

- **Custom resolutions:** five complete Windows reference acquisitions supported the
  fixed horizontal optical families and a dynamic native Y density (125 gray,
  400 and 450 RGB, 601 RGB, 900 gray). Exact common-extent comparisons at four
  resolutions corroborated the area-reduction and registration model after
  separate tone processing. The 601-dpi comparison was not pixel-identical, but
  the physical fractional model gave sub-pixel residual registration errors.
- **Full-platen 1200 dpi:** RGB, Gray and black-and-white outputs were
  visually confirmed good, with the expected dimensions and bit depth.
- **AFE feedback:** the fitted policy reproduced all 33 feedback words of a
  complete Windows reference sequence; nine unclipped reference gain ratios agreed with
  the candidate PGA model within 1.6%.
- **Shading tables:** an independent offline reconstruction of 16 complete
  calibration pairs at 150/300/600 dpi and two full-page 1200-dpi pairs
  reproduced the observed upload contents, including exceptional positions and
  padding. This validates the host table for the observed settings, not all
  sensor responses.
- **Motor curves:** the numerical model reproduces all 69 observed 300-dpi
  transfers (63,744 words).

## Packages and desktops

Earlier package revisions with a compatible Book Scan supported representative
physical 300-dpi Color acquisition, without dedicated scanner-group enrollment,
in Linux Mint 22.3, Debian 13, Ubuntu 26.04.1, Fedora 45 and openSUSE
Tumbleweed (x86-64 VirtualBox guests, one physical USB scanner). Per-guest
binary identities and ACL measurements were not collected. A later revision of
the shared DEB was installed on a Linux Mint 22.3 live session, where
ordinary-user discovery and a real scan succeeded; the mode, resolution, HOME
evidence and binary hash were not recorded.

Debian 12 and Fedora 44 are build and software-test targets, not physically
qualified systems. Continuous integration builds the two reference packages and
installs the same bytes in five more runtime environments (see
[Development](DEVELOPMENT.md#automated-package-ci)). The shared RPM still
needs its own physical acceptance, and results for earlier packages do not
qualify a new binary.

## Offline test coverage

Arithmetic coverage includes all 2,202 normal resolution/hardware-mode plans.
Unit, fault-injection and simulated USB transcript tests cover transfer
ordering, short and malformed replies, cancellation, lifecycle, attachment
changes and admission. The public suite needs no capture or manufacturer file.
The comparisons against reference captures quoted above were run in the
maintainer's separate research tree and are not distributed; only their
results are summarized here.

Synthetic AFE-limit cases also cover a gain target above the PGA maximum,
minimum-gain saturation and offset extrapolation/raise limits. The runtime
simulation verifies that a gain ceiling alone permits reuse of the final AFE
words and shading upload, while saturation and offset limits do not enter the
cache. The gain-limited reuse path has not yet been physically exercised on a
scanner exhibiting that limit; this coverage does not establish image quality.

## Package acceptance

Acceptance of a native package covers ordinary-user discovery and acquisition,
the actual binary identity, HOME/rest, a compatible frontend, refusal of
maintenance while busy, the installation lifecycle and lock-inode preservation.
Software-only checks and physical tests remain separate. The supervised
physical qualification tools are not needed for ordinary operation and are
not distributed.

## Remaining boundaries

Mechanical clearance, failed-sensor behavior, buffer-full backtracking and the
reuse of an unobserved attachment identity remain uncertain, and no emergency
software STOP has been demonstrated (see [Safety](SAFETY.md#known-limits)). The
maintained safety rules must not be weakened on the basis of an offline
comparison.
