# License and source provenance

The original standalone backend library (`sane/backend/`, `sane/standalone/`)
is distributed under GPL-2.0-or-later with the SANE linking exception.
Independent original tools, tests, build and packaging files and technical
text are GPL-2.0-or-later. See `REUSE.toml`, file-level notices, `LICENSE`
and `LICENSES/`. The exception applies to linking, not to modifications of
library code. Third-party material retains its applicable terms.

This backend uses the external SANE API and libusb. It does not vendor the
SANE Genesys implementation or the libusb library. The bundled GPL and SANE
exception texts come from SANE 1.4.0 `COPYING` and the `backend/dll.c` notice,
respectively. The test libusb header is a minimal mock interface, not the
libusb implementation.

SANE 1.4.0 is a technical reference: the fixed SDRAM register-value table
has an overlap with the upstream OpticFilm memory layout, independently
confirmed in successful USB register writes; the analog-front-end gain
model generalizes the datasheet equation also used by SANE. The production
implementation records necessary device configuration, observed USB
behavior and derived arithmetic, with Linux-specific safety policy.
The initialization profile is derived from manufacturer register settings
and cross-checked with USB observations; REG02 is adjusted for safe
initialization. No manufacturer configuration file, driver binary, raw USB
capture, scanned page or private analysis document is distributed here.

See [Hardware](HARDWARE.md#technical-references-and-remaining-limits) for
technical references and [Image pipeline](IMAGE_PIPELINE.md) for the
independently expressed calibration and image models. Preserve existing
notices and identify the origin and terms of any future third-party import.
The project is independent of Plustek, Genesys Logic and the SANE project.
