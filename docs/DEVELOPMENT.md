# Building, testing and packaging — OpticBook 4800

This guide covers building the backend, running the offline test suite and
producing native packages. Read [Architecture](ARCHITECTURE.md) for ownership
and [Safety](SAFETY.md) before changing controller or motor behavior. Offline
tests do not establish mechanical safety (see [Validation](VALIDATION.md)).

## Build boundaries

The shared C++ core is in `sane/backend/opticbook4800/`; the SANE adapter is in
`sane/standalone/`. `tools/opticbook4800_sources.py` defines the common source
sets. Production code does not depend on the Python test reference models. Keep
executable Git modes on scripts that are called directly.

The driver uses C++11, `-O1`, PIC, hidden visibility and an explicit ELF export
map. The standard build enables real libusb and all standard runtime
capabilities. The simulation uses the same runtime with synthetic hardware and
failing libusb stubs. The two builds are mutually exclusive. Set
`CXX=clang++` to select Clang, or `OPTICBOOK4800_WERROR=1` for strict warnings.
Package builds add the distribution hardening flags, keep the validated
optimization level and disable LTO.

### Library lifetime and ELF exports

Only the 13 `sane_opticbook4800_*` API entry points are exported. The link uses
`-z nodelete` deliberately: unloading the DSO would otherwise lose the
process-local incident provenance across a SANE exit/reinitialization, as shown
by an actual SANE loader test. `sane_exit()` still joins the worker, releases
the transport and the lock and closes the cancellation pipe. A C++ lifetime
guard uses the same shutdown path; it cannot handle arbitrary process
termination. Do not change this policy without equivalent provenance and
lifetime behavior.

Inspect the built library with `nm -D --defined-only`, `readelf -d` and
`readelf -n`. Regression coverage is in `tests/test_dso_lifecycle.py`.

## Offline simulation and tests

On Debian, Ubuntu or Linux Mint, install the development dependencies:

```sh
sudo apt install g++ make python3 libsane-dev sane-utils xsane
./tools/build_sane_backend.sh --simulation
./tools/run_xsane_simulation.sh scanimage -L
./tools/run_xsane_simulation.sh
```

The library is `build/simulation/libsane-opticbook4800.so.1`. The runner uses
a temporary SANE configuration, lock and diagnostic log, and the device name
identifies the simulation. It cannot communicate with the scanner or install a
system backend. A synthetic crop example:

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
cancellation, lock/USB ownership, fault injection, the SANE lifecycle and
packaging. `test-fast` runs the small pure-Python arithmetic checks;
`test-safety` compiles the motion/interlock, USB and journal tests; `test-full`
runs the complete offline suite. The independent Python calibration and shading
models under `tests/reference/` work on synthetic inputs. No manufacturer
binary, configuration file or capture is required. System SANE headers and
`scanimage` are required for the full loader coverage.

Use the simulation for new frontend behavior instead of physical motion where
possible. In tests, `OPTICBOOK4800_SIM_POWER_FILE` points to a file whose
content `off` simulates absence and `on N` with a changed number simulates a new
cold attachment. These controls are not hardware features.

### Development practice

Keep the plan arithmetic and the live authorization separate. Preserve the
independent readback checks and failure latches. Test edge geometry, positive
short transfers, malformed and failed replies, cancellation, lifecycle and
attachment changes. Document the evidence for any new material behavior, use
synthetic fault injection rather than inducing mechanical faults, and never
claim physical validation from successful simulated USB transactions.

## Hardware build and source installation

For ordinary installation, follow the [README](../README.md#from-source).
The source installer on Debian, Ubuntu and Linux Mint installs missing
build and runtime dependencies and compiles the backend itself. There is
no need to compile separately. To inspect the installation:

```sh
./tools/install_opticbook4800.sh status
```

Close every scanner frontend and poller, with the carriage at verified rest,
before installing or replacing the driver. The installer registers the library
with SANE, provisions the shared state and installs the administrator udev
rules. It refuses to overwrite a package-managed install, a busy or insecure
state or an unresolved legacy installation, rather than attempting an unsafe
automatic migration. Never replace the lock inode.

For development only, build the hardware library without installing it:

```sh
sudo apt install g++ python3 pkg-config libusb-1.0-0-dev libsane-dev
./tools/build_sane_backend.sh --hardware
```

This builds with a confirmation prompt and does not move or access the scanner.
`--hardware-package` is the noninteractive, build-only mode used by the native
packages. `./tools/install_opticbook4800.sh --library FILE` installs a previously
built standard library without recompiling; check its identity first.

## Native packages

Build with the target distribution (or a matching build container), not a newer
unrelated environment. The backend and Book Scan packages are independent. The
backend version is defined in `debian/changelog` and `rpm/opticbook4800-sane.spec`.

### DEB (Debian, Ubuntu, Linux Mint)

```sh
sudo apt install build-essential debhelper dpkg-dev pkg-config python3 libsane-dev libusb-1.0-0-dev
dpkg-buildpackage -b -us -uc
```

Run the build as an ordinary user; the binary is written to the parent
directory. Inspect it with `dpkg-deb -I FILE.deb` and `dpkg-deb -c FILE.deb`.
Install with `sudo apt install ./FILE.deb`. `sudo apt purge opticbook4800-sane`
removes the package-owned files and conffiles; `apt remove` keeps the
registration conffile, by Debian convention.

### RPM (Fedora and openSUSE)

The helper builds the committed `HEAD` with `rpmbuild -bb`, so commit the
intended source changes first. The output is under `build/rpm/`.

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

Inspect the RPM with `rpm -qpi`, `rpm -qpl`, `rpm -qpR` and
`rpm -qp --scripts`. Install with `sudo dnf install ./FILE.rpm` or
`sudo zypper install ./FILE.rpm`, using the ordinary distribution verification
policy: locally built, unsigned artifacts are not signed distribution packages.
Remove with `sudo dnf remove opticbook4800-sane` or
`sudo zypper remove opticbook4800-sane`. Do not force scriptlets or disable
SELinux to work around an installation failure.

### Package lifecycle

The package installs the hardware DSO in the distribution's SANE plugin path,
the SANE registration, the USB rules, the provisioning helper and the manual
(`man/sane-opticbook4800.5` in the source tree). It installs no research
fixtures or test programs. Dependency metadata is generated by the native
packaging tools.

Vendor udev rules live in `/usr/lib/udev/rules.d`; the source installer uses
`/etc/udev/rules.d`. Upgrades remove obsolete package-owned rules from the old
location and keep modified copies where the package manager supports it.
Administrator overrides take precedence, so inspect them and any backup before
changing them. Do not delete unrelated scanner configuration.

The maintainer scripts refuse a busy shared lock but do not hold it through the
whole package transaction, so keep clients closed throughout. They send no scan
or HOME command and never replace the lock inode. The provisioned state, group
and diagnostics survive removal, purge and reinstall.

## Automated package CI

`.github/workflows/packages.yml` and `tools/ci_packages.sh` build two x86-64
reference packages, then validate the same bytes in five additional runtime
environments:

| Reference build | Cross-installation targets |
| --- | --- |
| Debian 12 (`deb12`) | Debian 13, Ubuntu 24.04, Ubuntu 26.04 |
| Fedora 44 (`fc44`) | Fedora 45, openSUSE Tumbleweed |

Linux Mint 22.x uses the same DEB. Select `all` for the full matrix.
After publication, pushes to `main` also run it automatically.

CI builds without root privileges and checks installation in clean containers.
Cross-installation uses the same package bytes. Debian 13 runs the full offline
suite and isolated cross-UID journal checks; both reference compilers run
`make test-safety`. Loader, ELF exports, busy removal and lock preservation
are checked, not desktop ACLs or physical acquisition. No scanner, privileged
container or signing key is used. Fedora CI uses a hash-verified local
signature exception for reinstall only.

Artifacts include `SHA256SUMS`, the source commit, the container digest, the
OS/compiler and the package metadata. Package versions keep `~deb12` or `.fc44`.
Mutable image tags and package repositories mean that provenance is recorded,
not that builds are bit-for-bit reproducible.

## Releases

Each release contains the two native packages, `SHA256SUMS` and
`source-commit.txt`, generated from the identified source commit. The packages
are not signed and no APT/RPM repository is provided.
