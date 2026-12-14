# Plustek OpticBook 4800 — Linux / SANE

An independent Linux driver for the **Plustek OpticBook 4800** book scanner
(USB `07b3:1301`, Genesys Logic GL845). It is a standalone SANE backend, loaded
by standard SANE applications without modifying the upstream Genesys backend.
No background daemon or root privileges are needed for ordinary scanning.

<p align="center">
  <img src="docs/images/opticbook4800.webp" width="600"
       alt="Illustration of the Plustek OpticBook 4800 book scanner">
</p>

## Supported hardware

This driver supports the Plustek OpticBook 4800 with USB ID `07b3:1301`
(Genesys Logic GL845). The variant identified as OpticBook 4800 New
(USB ID `07b3:1823`) is not supported or tested.

To check your scanner before installation, connect and power it on, then
run `lsusb` and look for the USB ID `07b3:1301`.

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
preview, saving and physical-button actions (version 0.1.68 or newer is
required). XSane, Skanlite and `scanimage` can also use the driver.

## Installation

### From packages (recommended)

**[Download installation packages](https://github.com/egofree71/opticbook4800-sane/releases)**

Open the desired release and download its `.deb` or `.rpm` directly from
**Assets**. Each release contains one DEB and one RPM, not a different binary
for each distribution.

| Distribution | Package | Reference build |
| --- | --- | --- |
| Debian 12/13, Ubuntu 24.04/26.04, Linux Mint 22.x | `*_amd64.deb` | Debian 12 |
| Fedora 44/45, openSUSE Tumbleweed | `*.x86_64.rpm` | Fedora 44 |

The seven CI environments are tested with the reference builds, and Mint 22.3
has also been exercised with the shared DEB. These targets are not a guarantee
of compatibility with every distribution or hardware revision. If no release is
published yet, see the
[source installation instructions](#from-source).

Close every scanner application and wait until the carriage is at rest before
installing, upgrading or removing the package. Open a terminal in the download
directory containing only one version of the driver package:

```sh
sudo apt install ./opticbook4800-sane*.deb     # Debian, Ubuntu, Mint
sudo dnf install ./opticbook4800-sane*.rpm     # Fedora
sudo zypper install ./opticbook4800-sane*.rpm  # openSUSE
```

**APT note (Debian, Ubuntu, Linux Mint):** APT may print
`N: Download is performed unsandboxed as root` when its existing system account
`_apt` cannot access a local DEB in your private home folder. This is an
informational notice, not an installation error. If installation completes
successfully, no action is needed. Do not run `adduser` or change your home
folder permissions because of this message.

To check a download, put
`SHA256SUMS` next to it and run `sha256sum --ignore-missing --check SHA256SUMS`;
the intended file must be reported OK. Checksums are not package signatures.

The initial RPMs are unsigned. If openSUSE refuses an unsigned local RPM, use
`sudo zypper install --allow-unsigned-rpm ./opticbook4800-sane*.rpm` for that verified file
only, and do not change the system-wide signature policy. For any other
verification error, stop and report it.

To remove the package: `sudo apt purge opticbook4800-sane`,
`sudo dnf remove opticbook4800-sane` or `sudo zypper remove opticbook4800-sane`.

### From source

On Debian, Ubuntu or Linux Mint, download and extract the source archive
(or clone this repository), then open a terminal in the extracted source
directory. Close all scanner applications and wait until the carriage is at
rest. If the driver was installed from a package, purge that package first
with `sudo apt purge opticbook4800-sane`.

Run as your ordinary user:

```sh
./tools/install_opticbook4800.sh
```

The installer installs missing dependencies, builds the backend and configures
SANE and USB access. Answer `y` when asked to build the hardware backend.
For installer diagnostics and other build methods, see
[Development](docs/DEVELOPMENT.md#hardware-build-and-source-installation).

### Check scanner access

Connect and power on the scanner, then run:

```sh
scanimage -L
```

On a logind desktop no group enrollment is normally required. Use the scanner
as an ordinary user and never run the scanning frontend with `sudo`. For
headless systems, see [access and permissions](docs/TROUBLESHOOTING.md#access-and-permissions).

## Using SANE

```sh
scanimage -d opticbook4800:opticbook4800 --mode Color \
    --resolution 300 --format=pnm > page.ppm
```

Use mode `Gray` for grayscale and `Lineart` for black and white. The latter
supports a manual threshold (0–255, default 129) or adaptive thresholding:

```sh
scanimage -d opticbook4800:opticbook4800 --mode Lineart \
    --resolution 300 --adaptive-threshold=yes --format=pnm > page.pbm
```

Both axes of the selected rectangle must span at least 12.7 mm. Preview uses
the same acquisition path. A full-platen 1200-dpi scan takes roughly 95 seconds
of main transfer in Color or 50 seconds in Gray/Lineart, plus preparation and
return, and needs at least 2 GB of memory for the backend and the frontend
together. On a live system, use persistent output storage. A smaller selected
area reduces the acquired frame size.

The backend exposes the native buttons; the frontend decides what each button
does. Use only one button-polling frontend at a time. Page numbering, rotation,
document saving and the automatic standby policy belong to the frontend. The
options are described in the `sane-opticbook4800(5)` manual page
(`man sane-opticbook4800` with a package installation, or
[the manual source](man/sane-opticbook4800.5)).

## Safety

A completed image is not proof that the carriage has returned to mechanical
rest. Read through SANE EOF and let the backend finish its return before
disconnecting power or USB. Cancellation is a controlled operation, not an
emergency stop. If motion becomes abnormal, cut scanner power and never force
the carriage by hand. Do not bypass an uncertain-state refusal, retry a failed
powered recovery or delete the shared lock to make a scan start. The full
contract is in [Safety](docs/SAFETY.md).

## Validation and limits

Representative Linux scans at preset and custom resolutions up to 1200 dpi,
selected areas, cancellation and restart, buttons and standby have been
physically exercised. A comparative campaign against the manufacturer's Windows
software on one scanner covered 76 acquisition outcomes (72 images and four
planned cancellations) and found no required backend correction. This does not
establish absolute image accuracy, compatibility with every hardware revision
or recovery from every mechanical fault. Details are in
[Validation](docs/VALIDATION.md).

## Documentation

| Document | Contents |
| --- | --- |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Diagnostics, permissions, logs and how to report a problem |
| [Safety](docs/SAFETY.md) | Admission, recovery, cancellation, standby and known limits |
| [Validation](docs/VALIDATION.md) | What has been verified, and where the evidence stops |
| [Architecture](docs/ARCHITECTURE.md) | Components, ownership, scan lifecycle, concurrency and the SANE contract |
| [Hardware](docs/HARDWARE.md) | GL845 protocol, motor and memory arithmetic, shading formats, buttons |
| [Image pipeline](docs/IMAGE_PIPELINE.md) | Raw geometry, calibration mathematics, registration, reduction and thresholding |
| [Development](docs/DEVELOPMENT.md) | Builds, offline tests and native packages |
| [Licensing](docs/LICENSING.md) | Source scope, provenance and notices |

## Feedback and license

Copyright © 2026 Philippe De Pol.

Bug reports, hardware reports and suggestions are welcome through GitHub Issues;
see [Reporting a problem](docs/TROUBLESHOOTING.md#reporting-a-problem).

This is an independent project, not an official Plustek or SANE release. The
backend library is licensed under GPL-2.0-or-later with the SANE linking
exception; independent tools, tests and project documentation use
GPL-2.0-or-later; the project-generated illustration is covered by CC0-1.0.
See the license texts, the file-level notices and
[Licensing](docs/LICENSING.md).
