# Plustek OpticBook 4800 — Linux / SANE

An independent Linux driver for the **Plustek OpticBook 4800** book scanner
(USB `07b3:1301`, Genesys Logic GL845). It is a standalone SANE backend,
loaded by standard SANE applications without modifying the upstream
Genesys backend. No background daemon or root privileges are needed for
ordinary scanning.

<p align="center">
  <img src="docs/images/opticbook4800.webp" width="600"
       alt="Illustration of the Plustek OpticBook 4800 book scanner">
</p>

## Features

- Color (RGB8), hardware grayscale and 1-bit black-and-white scanning.
- Every integer resolution from 100 to 1200 dpi (default 300).
- Selected-area acquisition, reducing unnecessary carriage travel and USB data.
- Calibration reuse for compatible successive pages.
- Progressive image delivery, checked cancellation and return to HOME.
- Manual or adaptive black-and-white thresholding.
- Four physical button sensors and explicit firmware standby controls.
- Automatic USB access for the active local desktop session.

The separate Qt 6 [Book Scan](https://github.com/egofree71/opticbook4800-book-scan)
application provides a book-oriented workflow: page numbering, rotation,
preview, saving and physical-button actions. XSane, Skanlite and `scanimage`
can also use the driver. Book Scan 0.1.68 or newer is required when using that application.

## Installation

**[Download installation packages](https://github.com/egofree71/opticbook4800-sane/releases)**

Open the desired release and download its `.deb` or `.rpm` directly from
**Assets**. No GitHub Actions download or ZIP extraction is required.
Choose the x86-64 package format for your distribution. Each release contains
one DEB and one RPM, not a different binary for each distribution.

| Distribution | Package | Reference build |
| --- | --- | --- |
| Debian 12/13, Ubuntu 24.04/26.04, Linux Mint 22.x | `*_amd64.deb` | Debian 12 |
| Fedora 44/45, openSUSE Tumbleweed | `*.x86_64.rpm` | Fedora 44 |

The reference builds and cross-installations test the seven CI environments;
Mint 22.3 has also been exercised with the shared DEB. These targets are not
an assurance of compatibility with every distribution or hardware revision.
If no release is published yet, use the source build instructions.
Pre-releases are listed on the same Releases page. Download `SHA256SUMS`
alongside the package and check its bytes in the download directory:
`sha256sum --ignore-missing --check SHA256SUMS`. Confirm that the intended
filename is reported OK. Checksums are not package signatures.

Close every scanner application and wait for the carriage to be at rest
before installation, upgrade or removal. Book Scan is optional; use a
compatible version (0.1.68 or later) if installed.

On Debian, Ubuntu or Linux Mint, install a trusted local DEB using APT:

```sh
sudo apt install ./opticbook4800-sane_VERSION_amd64.deb
```

Replace the filename with the actual downloaded filename. For Fedora and
openSUSE, respectively:

```sh
sudo dnf install ./FILE.rpm
sudo zypper install ./FILE.rpm
```

The initial RPMs are unsigned. If openSUSE refuses an unsigned local RPM, after verifying its checksum,
use `sudo zypper install --allow-unsigned-rpm ./FILE.rpm` for that trusted
file only. Do not change the system-wide signature policy. For other
verification errors, stop and report the failure. See the
[build and package guide](docs/DEVELOPMENT.md#native-packages) for RPM,
source installation, permissions and troubleshooting.

On a logind desktop, no group enrollment is normally required. Use the
scanner as an ordinary user; never run the scanning frontend with sudo.
For headless systems, see [access policy](docs/DEVELOPMENT.md#access-policy).

## Using SANE

```sh
scanimage -L
scanimage -d opticbook4800:opticbook4800 --mode Color \
    --resolution 300 --format=pnm > page.ppm
```

Use mode `Gray` for grayscale and `Lineart` for black and white. The latter
supports a manual threshold (0–255, default 129) or adaptive thresholding:

```sh
scanimage -d opticbook4800:opticbook4800 --mode Lineart \
    --resolution 300 --adaptive-threshold=yes --format=pnm > page.pbm
```

Both axes of the selected rectangle must span at least 12.7 mm. Preview
uses the same acquisition path. For full-platen 1200-dpi scanning, allow
roughly 95 seconds of main transfer in Color or 50 seconds in Gray/Lineart,
plus preparation and return. Keep at least 2 GB of memory available for the
backend and frontend together, and use persistent output storage on a Live
system. A smaller selected area reduces the acquired frame size.

The backend exposes the native buttons; the frontend decides what each
button does. Use only one button-polling frontend at a time. Page numbering,
rotation, document saving and automatic standby policy belong to the frontend.

## Safety and troubleshooting

A completed image is not itself proof that the carriage has returned to
mechanical rest. Read through SANE EOF and allow the backend to finish its
return before disconnecting power or USB or beginning maintenance.
Cancellation is a controlled operation, not an emergency motor stop.

If motion becomes abnormal, cut scanner power; never force the carriage by
hand. Do not bypass an uncertain-state refusal, retry a failed powered
recovery or delete the shared lock to make a scan start. See the
[hardware safety contract](docs/HARDWARE.md#safety-and-recovery) and
[diagnostics](docs/DEVELOPMENT.md#diagnostics).

## Validation and limits

Representative Linux scans at preset and custom resolutions through 1200 dpi,
selected areas, cancellation/restart, buttons and standby have been physically
exercised. A comparative Windows/Linux campaign on one scanner covered 76
acquisition outcomes (72 images and four planned cancellations). It found no
required backend correction. This does not establish absolute image accuracy,
compatibility with all hardware revisions or recovery from every mechanical
fault. See [validation](docs/DEVELOPMENT.md#validation-and-limitations).

## Technical documentation

| Document | Contents |
| --- | --- |
| [Architecture](docs/ARCHITECTURE.md) | Components, ownership, scan lifecycle, concurrency and SANE contract |
| [Hardware](docs/HARDWARE.md) | GL845 protocol, motor and memory arithmetic, calibration, safety and evidence limits |
| [Image pipeline](docs/IMAGE_PIPELINE.md) | Raw geometry, calibration mathematics, registration, reduction and thresholding |
| [Development](docs/DEVELOPMENT.md) | Builds, tests, native packages, diagnostics and physical qualification |

## Feedback and license

Bug reports and feature suggestions are welcome through GitHub Issues.
Development is handled by the maintainer; external pull requests are not
accepted at this time. This policy does not restrict the rights granted by
the software license.

This is an independent project, not an official Plustek or SANE release.
See [licensing and provenance](docs/LICENSING.md) for source scope.

The backend library is licensed under GPL-2.0-or-later with the SANE linking
exception; independent tools, tests and project documentation use
GPL-2.0-or-later. See the accompanying license texts and file-level notices.
