# Project state — OpticBook 4800 SANE backend

This is the standalone Linux distribution tree for the Plustek OpticBook
4800 (USB `07b3:1301`). The C++11 backend and separate Qt 6 Book Scan frontend
communicate through SANE; the backend has no background daemon. The current
package revision is `0.1.0~pre1-5` (pre-release candidate).

## Current scope

- Color RGB8, hardware Gray8 and host Lineart; every integer 100–1200 dpi.
- Full-platen and selected-area scans, calibration reuse, progressive image
  delivery, controlled cancellation and separately verified return to rest.
- Four native button sensors, explicit stationary standby/wake controls,
  shared scanner lock, independent USB claim and persistent diagnostics.
- Two x86-64 reference packages (Debian 12 DEB and Fedora 44 RPM); five
  additional cross-install targets. Mint 22.x uses the same DEB.

## Evidence and remaining checks

Representative physical qualification on one scanner covers modes and
resolutions through 1200 dpi, selected areas, recovery, cancellation/restart,
buttons and standby. The comparative campaign found no required backend
correction. Prior native packages were physically exercised on five Linux
systems, and the shared DEB was used successfully on Mint 22.3 Live.
See [Development](DEVELOPMENT.md#validation-and-limitations) for exact scope
and limitations. These results do not qualify every new package binary.

The distribution tree must pass its own offline CI, native package builds
and installation matrix. The first published artifacts require targeted
physical acceptance; do not reuse earlier package bytes as release assets.
The shared RPM acceptance and final release artifact checks are outstanding
until explicitly recorded. Upstream SANE integration is separate.

Do not bypass interlocks or reconcile UNCERTAIN without verified physical
recovery. A successful simulated operation does not prove mechanical safety.

## Documentation

- [Architecture](ARCHITECTURE.md): ownership, SANE lifecycle and concurrency.
- [Hardware](HARDWARE.md): protocol facts, planning and safety contract.
- [Image pipeline](IMAGE_PIPELINE.md): calibration and image presentation.
- [Development](DEVELOPMENT.md): tests, installation, CI and physical evidence.
- [Licensing](LICENSING.md): source scope, provenance and notices.
