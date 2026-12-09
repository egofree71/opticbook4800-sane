# Development, packaging and validation — OpticBook 4800

This guide is for maintaining the standard backend. Read
[Architecture](ARCHITECTURE.md) for ownership and
[Hardware](HARDWARE.md#safety-and-recovery) before changing controller
or motor behavior. Offline tests do not establish mechanical safety.

## Build boundaries

The shared C++ core is in `sane/backend/opticbook4800/`; the SANE adapter
is in `sane/standalone/`. `tools/opticbook4800_sources.py` defines the
common source sets. Production code does not depend on test or research
scripts. Keep executable Git modes on scripts called directly.

The driver uses C++11, `-O1`, PIC, hidden visibility and an explicit ELF
export map. The standard build enables real libusb and all standard
runtime capabilities. Simulation uses the same runtime with synthetic
hardware and failing libusb stubs. These are mutually exclusive builds.
Set `CXX=clang++` to select Clang or `OPTICBOOK4800_WERROR=1` for strict
warning checks. Package builds additionally use distribution hardening
flags, preserving the validated optimization level and disabling LTO.

### Library lifetime and ELF exports

Only 13 `sane_opticbook4800_*` API entry points are exported. The link uses
`-z nodelete` deliberately: unloading the DSO otherwise loses process-local
incident provenance across SANE exit/reinitialization, as established by an
actual SANE loader test. `sane_exit()` still joins the worker, releases the
transport and lock and closes the cancellation pipe. A C++ lifetime guard
uses the same shutdown path; it cannot handle arbitrary process termination.
Do not change this policy without equivalent provenance and lifetime behavior.

Inspect the actual library using `nm -D --defined-only`, `readelf -d` and
`readelf -n`. Regression coverage is in `tests/test_dso_lifecycle.py`.

## Offline simulation and tests

On Debian/Ubuntu/Linux Mint, install the development dependencies:

```sh
sudo apt install g++ make python3 libsane-dev sane-utils xsane
./tools/build_sane_backend.sh --simulation
./tools/run_xsane_simulation.sh scanimage -L
./tools/run_xsane_simulation.sh
```

The library is `build/simulation/libsane-opticbook4800.so.1`. The runner
uses a temporary SANE configuration, lock and diagnostic log; the device
name identifies the simulation. It cannot communicate with the physical
scanner or install a system backend. Example synthetic crop:

```sh
./tools/run_xsane_simulation.sh scanimage -d opticbook4800:opticbook4800 \
    -l 10 -t 20 -x 50 -y 60 --format=pnm > crop.pnm
```

```sh
make test-fast
make test-safety
make test-full
```

The targets cover arithmetic, synthetic acquisitions, image presentation,
cancellation, lock/USB ownership, fault injection, SANE lifecycle and
packaging. `test-fast` runs the small pure-Python arithmetic and script
checks; `test-safety` compiles the motion/interlock, USB and journal tests;
`test-full` runs the complete public offline suite. The independent Python
calibration and shading models under `tools/research/` work on synthetic
inputs. No manufacturer binary, configuration file or capture is required.
System SANE headers and `scanimage` are required for full loader coverage.

Use the standard simulation for new frontend behavior instead of physical
motion where possible. In tests, `OPTICBOOK4800_SIM_POWER_FILE` points to a
file whose content `off` simulates absence and `on N` with a changed number
simulates a new cold attachment. These controls are not hardware features.

### Development practice

Keep the plan arithmetic and live authorization separate. Preserve the
independent readback checks and failure latches. Test edge geometry,
positive short transfers, malformed/failed replies, cancellation, lifecycle
and attachment changes. Document evidence for new material behavior; use
synthetic fault injection rather than inducing mechanical faults. Do not
claim physical validation from successful simulated USB transactions.

## Hardware build and source installation

The normal hardware build requires real libusb headers in addition to the
simulation dependencies. On Debian-family distributions:

```sh
sudo apt install build-essential pkg-config libusb-1.0-0-dev libsane-dev
./tools/build_sane_backend.sh --hardware
```

This builds with confirmation but does not move or access the scanner.
`--hardware-package` is the noninteractive build-only mode used by native
packages. Prefer packages for deployment; use the following source installer
for development on Debian/Ubuntu/Mint:

```sh
./tools/install_opticbook4800.sh
./tools/install_opticbook4800.sh status
```

Close every scanner frontend/poller at verified physical rest before
installing or replacing the driver. Do not start a consumer during
maintenance. The installer registers the library with SANE, provisions
shared state and installs administrator udev rules. It refuses a
package-managed overwrite, busy/insecure state or unresolved legacy
installation rather than performing an unsafe automatic migration.
`--library FILE` installs a previously built standard library. Check its
identity first. Never replace the shared lock inode.

## Native packages

Use the target distribution (or matching build container), not a newer
unrelated environment. Backend and Book Scan packages are independent.
The current recipes use backend version `0.1.0~pre1-5`, require Book Scan
0.1.68 or later if installed, and use the standard hardware library.

### DEB (Debian, Ubuntu, Linux Mint)

```sh
sudo apt install build-essential debhelper dpkg-dev pkg-config python3 libsane-dev libusb-1.0-0-dev
dpkg-buildpackage -b -us -uc
```

Run the build as an ordinary user. The binary is written to the parent
directory. Inspect it with `dpkg-deb -I FILE.deb` and `dpkg-deb -c FILE.deb`.
Install using `sudo apt install ./FILE.deb` (substitute the actual filename),
with the compatible frontend if applicable. Use `sudo apt purge
opticbook4800-sane` to remove package-owned files and conffiles; `apt remove`
leaves the registration conffile by Debian convention.

### RPM (Fedora and openSUSE)

The helper builds committed `HEAD` with `rpmbuild -bb`; commit intended
source changes before building. Output is under `build/rpm/`.

Fedora:

```sh
sudo dnf install git rpm-build gcc-c++ python3 pkgconf-pkg-config sane-backends-devel libusb1-devel util-linux findutils coreutils
bash tools/build_rpm.sh
```

openSUSE Tumbleweed:

```sh
sudo zypper install git rpm-build gcc-c++ python3 pkg-config sane-backends-devel libusb-1_0-devel util-linux findutils coreutils
bash tools/build_rpm.sh
```

Inspect the intended RPM with `rpm -qpi`, `rpm -qpl`, `rpm -qpR` and
`rpm -qp --scripts`. Install using the native package manager (`sudo dnf
install ./FILE.rpm` or `sudo zypper install ./FILE.rpm`), substituting the
actual trusted package filename. Use the ordinary distribution verification
policy; locally built unsigned artifacts are not signed distribution packages.
Remove with `sudo dnf remove opticbook4800-sane` or `sudo zypper remove
opticbook4800-sane`. Do not force scriptlets or disable SELinux to work
around an installation failure.

### Package lifecycle

The package installs the hardware DSO in the distribution SANE plugin path,
SANE registration, USB rules, provisioning helper and the manual
(`docs/upstream/sane-opticbook4800.man` in the source tree).
It does not install research fixtures or test programs. Dependency metadata
is generated by the native packaging tools.

Vendor udev rules live in `/usr/lib/udev/rules.d`; the manual installer uses
`/etc/udev/rules.d`. Upgrades remove obsolete package-owned rules in the
old location, preserving modified copies where the package manager supports
it. Administrator overrides take precedence; inspect them and any backup
before changing them. Do not delete unrelated scanner configuration.

The maintainer scripts refuse a busy shared lock but do not continuously
hold it through a package transaction. Keep clients closed throughout.
They send no scan or HOME command and never replace the lock inode. The
provisioned state, group and diagnostics survive removal/purge/reinstall.
A device-specific udev `change` event refreshes permissions, not power or
USB reset. If the refresh fails, reconnect only at verified physical rest.

## Access policy

| Object | Policy |
| --- | --- |
| `70-opticbook4800.rules` | Adds `uaccess` for the active local logind session before seat ACL processing |
| `99-opticbook4800.rules` | USB `07b3:1301`, `root:opticbook4800`, mode `0660` |
| `/var/lib/opticbook4800` | Root-owned directory, `0755` |
| `scanner.lock` in that directory | Root-owned regular single-link file, `0644`, opened read-only and exclusively flocked |
| Shared diagnostics | Restricted group log, separate from the lock |
| Private fallback diagnostics | `$XDG_STATE_HOME/opticbook4800/scanner.log`, or `~/.local/state/opticbook4800/scanner.log` |

An ordinary user can acquire the advisory lock but cannot write or replace
the inode. That is an availability trade-off, not a USB permission grant.
USB access is checked independently. Do not make the device world-writable
or use a per-user scanner lock. Never change backing mounts while clients
are active. A downgrade to the old private-lock permission layout requires
reviewed administrative migration, not deletion of the current lock.

The active local graphical account normally needs no group enrollment.
For headless/non-logind use, an administrator can explicitly authorize
an account with `sudo usermod -aG opticbook4800 USER`; replace USER with
the intended account and renew its session. The package does not guess
which user to enroll. Private log directories use mode `0700` and files
`0600`. Neither a missing nor an edited diagnostic log is motion authority.

## Automated package CI

`.github/workflows/packages.yml` and `tools/ci_packages.sh` build two
x86-64 reference packages, then validate the same bytes in five additional
runtime environments:

| Reference build | Cross-installation targets |
| --- | --- |
| Debian 12 (`deb12`) | Debian 13, Ubuntu 24.04, Ubuntu 26.04 |
| Fedora 44 (`fc44`) | Fedora 45, openSUSE Tumbleweed |

Linux Mint 22.x uses the same DEB. The workflow supports a manual target
or `all`; selecting a cross target builds the corresponding reference
package first. Public pushes and pull requests to `main` run the full matrix.

A non-root container build is followed by installation checks in a clean
container from the same image ID. Cross-installation never rebuilds or
modifies the artifact. No scanner, privileged container or release-signing
key is used. Debian 13 additionally runs the complete public offline suite
and isolated cross-UID journal checks. Both reference compilers run
`make test-safety`. Runtime checks cover the real loader, ELF exports,
busy removal and lock preservation across reinstall/removal. They do not
establish real desktop ACL or acquisition behavior. Fedora's local unsigned
CI reinstall uses a narrowly scoped signature exception after checking the
artifact hash; it is not a general release signature policy.

Artifacts include SHA256SUMS, source commit, container digest, OS/compiler
and package metadata. Native package versions retain `~deb12` or `.fc44`;
mutable image tags and package repositories mean provenance is recorded,
not bit-for-bit reproducibility. Build distributable packages from the
reviewed distribution tree and verify checksums and release metadata.

## Draft releases

Open **Actions → Prepare release → Run workflow**, select the reviewed
source branch and click **Run workflow**. Public releases require `main`.
The tag is derived from `debian/changelog`, including the packaging revision
(`~pre` becomes `-pre` in the Git tag), and shown in the run summary. No
manual version, tag or CLI command is needed. Ordinary **Linux packages**
runs and pushed tags do not create releases.

Prepare public candidates only from the reviewed distribution tree in
`egofree71/opticbook4800-sane`. Build fresh assets from the exact reviewed
commit; do not reuse qualification artifacts.

The request and collector tests run before the two reference builds and five cross-installations,
which uses the existing `packages.yml` reusable workflow. After all jobs pass, a separate
job downloads artifacts from that run, checks their source commit, version,
distribution, architecture and original SHA-256, then collects the two
binary files, combined `SHA256SUMS` and `source-commit.txt`. The reference
build suffixes are omitted and tildes replaced by hyphens in release asset
names; package bytes and native version metadata are unchanged. No source archives from the build or
private research records are uploaded. GitHub automatically offers the
source archives of the tagged distribution tree.

Only the draft job has release-write permission. After asset verification,
it creates a lightweight tag on the exact tested commit (or reuses an
existing matching tag), then creates the draft with the repository's
built-in token. An existing release or a tag pointing elsewhere is rejected.
The read-only validation job may not see existing drafts; the write job
checks again.
After upload, all four custom asset names and SHA-256 digests reported by
GitHub must match the local files, including both metadata files. Only
publish after a successful **Prepare release** run.
Check the draft's assets, notes, source revision, licenses,
confidentiality, compatibility and native package acceptance before clicking
**Publish release**. Driver `-preN` tags set the prerelease flag automatically. If a failed
upload left a draft, delete only that draft before retrying on the same tested commit; an existing matching tag
can be reused. Do not delete or overwrite a published release or move its
tag. If artifacts have expired, rerun the whole workflow on that commit.
Never reuse a packaging revision for a different commit; increment it instead.
Enable immutable releases in the public distribution repository before its
first public release (Settings), but leave them disabled for private tests.
The workflow does not sign packages or create an APT/RPM repository.
The hosted draft workflow and exact published binaries still require validation.

Local collector tests (no scanner or package build needed):

```sh
python3 -m unittest discover -s tools -p test_collect_release_assets.py -q
```

## Diagnostics

Run as an ordinary user at verified rest with no other scanner consumer:

```sh
scanimage -L
scanimage -d opticbook4800:opticbook4800 -A
SANE_DEBUG_OPTICBOOK4800=3 scanimage -L
```

Verify the installed binary path, revision, SHA-256 and ELF Build ID,
not just a version string. Check USB-node permissions, the trusted lock
and logs if enumeration or acquisition fails. Enumeration is not proof
that scanning is authorized or functional.

| `SANE_DEBUG_OPTICBOOK4800` | Console detail |
| --- | --- |
| 0 or negative | Errors |
| 1 (default) | Errors and warnings |
| 2 | Plus information and session events |
| 3 or higher | Plus debug, register observations and timing |

Diagnostics go to stderr, never into image stdout. The optional rotating
`scanner.log` retains at least INFO during a journaled scan. It includes
session outcomes such as `SCAN_RESTED`, `CANCEL_RESTED` and `UNCERTAIN`.
A read-only SANE `last-cycle-failed` option reports a worker failure once
`scan-busy` clears; it is not a live hardware-health probe. Normal
cancellation is not itself failure. Logging is not a recovery interlock.
Unexpected exceptions retain phase and first-error context and translate
at the SANE boundary to `NO_MEM` or `IO_ERROR` as appropriate.

When reporting a problem, include software/package version, distribution,
Build ID, relevant stderr and last session events. Review logs for personal
information before sharing. Stop on abnormal motion, failed return or
uncertain physical state; follow [Hardware](HARDWARE.md#safety-and-recovery)
rather than retrying to collect more data.

## Physical validation

The supervised SANE validator uses the installed standard hardware backend.
It does not install the driver or issue experimental motor commands.
Inspect a scenario before use:

```sh
./tools/validate_opticbook4800.sh --campaign partial-platen --list
```

For a relevant campaign, verify the installed binary and physical rest,
use a fixed target, close other consumers and provide persistent output
storage. The maintained validator can use passive USB capture through
`tools/usbmon_capture.sh`; `--no-usb-capture` omits that evidence explicitly.
For example, use `--campaign custom-resolutions --output /path/to/validation`
with an existing directory outside the repository.
The user stays with the scanner and answers physical checkpoints only
when their stated conditions hold; Enter/EOF declines. Stop on abnormal
motion/sound, failed transfer or uncertain return. Do not repeat deliberate
incidents to validate host-only changes. Planned cancellation and normal
rest must be checked separately from the image output.

Native-package acceptance includes ordinary-user discovery and acquisition,
actual binary identity, HOME/rest, compatible frontend, busy-maintenance
refusal, installation lifecycle and lock-inode preservation. Software-only
checks and physical tests remain separate.

## Validation and limitations

The following is a summary of representative completed evidence, not a
claim of complete qualification of all requests or all package artifacts.
Physical results concern one OpticBook 4800 specimen.

| Scope | Result and limitation |
| --- | --- |
| Normal scans, 20–26 Nov 2026 | All twelve mode/preset combinations at 100/200/300/600 dpi; all three 1200-dpi modes visually checked at 10200 × 14040. |
| Recovery/reference, 25 Nov | Two stationary off-HOME cold recoveries followed by full transfers; first image visually confirmed. Shallow bounded-count referencing and warm admission exercised. Failed-sensor and near-edge behavior not established. |
| Custom resolutions, 28–29 Nov | Representative 22-request campaigns passed; warm profile changes, 301/601 RGB early cancel/restart, dimensions and byte budgets. Mixed-tone odd-width Lineart passed. Absolute scale not independently measured. |
| Progressive delivery, 30 Nov | Representative scans and mid-image cancellation in SANE clients; later restart log reports 37 successes and five cancellations, all 42 reaching rest. |
| Adaptive threshold, 2 Dec | Manual/adaptive 300, adaptive 600, cancel/restart and preview/crop; later comparison exercised adaptive 1200. No exhaustive glyph/OCR validation. |
| Selected area, 3–6 Dec | Even-width raw correction and representative selected-area acquisitions verified. Not all crop placements or fault paths were tested. |
| Standby, 4 Dec | Stationary disarm and fresh countdown, expiry/wake, cold HOME arming without movement, ordinary acquisition/rearm. Not all wake buttons or near-expiry races independently tested. |
| Comparative qualification, 6 Dec | 76 acquisition outcomes, 72 images and four planned cancellations; independent review found no necessary driver/frontend correction. |
| Client compatibility, 7 Dec | Book Scan and XSane installed smoke checks reported three GOOD/SCAN_RESTED cycles including binary. Exact threshold settings/appearance not inferable from logs. |

### Image and throughput comparisons

The final comparative campaign covered Linux and Windows acquisitions with
matching nominal settings and representative full/partial geometry. Crop-dependent
Windows automatic levels accounted for substantial color differences in an
offline model; raw Windows pixels before presentation were unavailable. The largest
paired main-transfer time difference was 15.726 ms; the median paired calibration-span difference was +0.388 s for the 21
pairs that both calibrated. Median preparation difference was +0.829 s
for those pairs, and +0.403 s for the two pairs with no new calibration
reads. These are measured phase comparisons,
not UI latency or a claim of identical raw USB payloads. Absolute color and
geometry accuracy remain outside the demonstrated evidence.

### Desktop and packaging evidence

The `0.1.0~pre1-2` package with compatible Book Scan supported representative
physical 300-dpi Color acquisition without dedicated scanner-group enrollment
in Linux Mint 22.3, Debian 13, Ubuntu 26.04.1, Fedora 45 and Tumbleweed x86-64
VirtualBox guests (one physical USB scanner). Exact per-guest binary IDs and
ACL measurements were not collected; separate HOME evidence was not recorded
for all guests. Later packaging revisions preserve material sequences but have their own
artifact acceptance scope. On 9 December the `~pre1-4~deb12` driver and
Book Scan `0.1.68-3~deb12` were installed on Mint 22.3 Live; ordinary-user
discovery and a successful real scan were reported. The exact mode, DPI,
HOME/log evidence and binary hashes were not recorded. The corresponding
shared RPM physical acceptance and the fresh distribution-tree artifacts
remain separate checks. Debian 12 and Fedora 44 are build and software-test
targets, not independently physically qualified systems.

### Remaining verification boundaries

Arithmetic coverage includes all 2,202 normal resolution/hardware-mode plans.
Synthetic fault and loader regressions cover the standard software path;
mechanical clearance, failed-sensor behavior, buffer-full backtracking and
unobserved attachment identity reuse remain uncertain. No general emergency
software STOP has been demonstrated. The maintained safety rules must not
be weakened on the basis of an offline comparison.

The source includes standalone SANE metadata and a manual under
`docs/upstream/`; these are not evidence of upstream acceptance. Preserve
license notices and provenance of any reused material. Any future SANE
integration must respect the upstream build and backend conventions as well
as the existing material safety contract.
