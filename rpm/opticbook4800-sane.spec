# SPDX-License-Identifier: GPL-2.0-or-later
# Standalone binary package; build on the reference or target distribution.
%global debug_package %{nil}
# Do not enable whole-program optimization for the qualified hardware backend.
%global _lto_cflags %{nil}
# Private SANE plugin, not a public link-time library.
%global __provides_exclude_from ^%{_libdir}/sane/.*$

Name:           opticbook4800-sane
Version:        0.1.0~pre1
Release:        5%{?dist}
Summary:        SANE backend for the Plustek OpticBook 4800
License:        GPL-2.0-or-later AND (GPL-2.0-or-later WITH SANE-exception)
URL:            https://github.com/egofree71/opticbook4800-sane
Source0:        %{name}-%{version}.tar.gz

BuildRequires:  gcc-c++
BuildRequires:  /usr/bin/pkg-config
BuildRequires:  python3
BuildRequires:  pkgconfig(libusb-1.0)
BuildRequires:  pkgconfig(sane-backends)
BuildRequires:  util-linux
BuildRequires:  findutils
BuildRequires:  coreutils
Conflicts:      opticbook4800-book-scan < 0.1.68
Requires:       sane-backends
Requires:       /usr/bin/udevadm
Requires(pre):  /usr/bin/flock
Requires(pre):  /usr/bin/find
Requires(preun): /usr/bin/flock
Requires(post): /usr/bin/python3
Requires(post): /usr/sbin/groupadd
Requires(post): /usr/bin/getent
Requires(post): /usr/bin/cut

%description
Independent USB scanner backend for color, grayscale and lineart acquisitions,
selected areas and front-panel button sensors.

%prep
%setup -q

%build
%if 0%{?fedora}
%set_build_flags
%else
export CXXFLAGS="%{optflags}"
# Preserve distribution linker flags where available.
export LDFLAGS="${LDFLAGS:-%{?build_ldflags}}"
%endif
bash tools/build_sane_backend.sh --hardware-package

%install
install -D -m 0644 build/libsane-opticbook4800.so.1 %{buildroot}%{_libdir}/sane/libsane-opticbook4800.so.1
install -D -m 0644 debian/backend.conf %{buildroot}%{_sysconfdir}/sane.d/dll.d/opticbook4800
install -D -m 0644 sane/udev/70-opticbook4800.rules %{buildroot}%{_prefix}/lib/udev/rules.d/70-opticbook4800.rules
install -D -m 0644 sane/udev/99-opticbook4800.rules %{buildroot}%{_prefix}/lib/udev/rules.d/99-opticbook4800.rules
install -D -m 0644 tools/provision_scanner_state.py %{buildroot}%{_prefix}/lib/opticbook4800/provision_scanner_state.py
install -D -m 0644 docs/upstream/sane-opticbook4800.man %{buildroot}%{_mandir}/man5/sane-opticbook4800.5

%check
python3 -m unittest discover -s tests -p test_rpm_package.py -q
python3 -m unittest discover -s tests -p test_debian_package.py -q
python3 -m unittest discover -s tests -p test_install.py -q

%pre
set -- install
set -e

# The existing lock must not be busy before replacing the library. This
# check does not reserve it across package-manager phases; close all clients.
case "$1" in
install|upgrade)
    if command -v systemctl >/dev/null 2>&1; then
        unit=opticbook4800-buttons.service
        status=$(systemctl is-enabled "$unit" 2>/dev/null) || true
        if systemctl is-active --quiet "$unit" 2>/dev/null ||
           [ "$status" = enabled ] || [ "$status" = enabled-runtime ]; then
            echo "OpticBook 4800: retire $unit at verified rest before installing." >&2
            exit 1
        fi
    fi
    # Reject known legacy motion records before the package manager can replace the library.
    # The shared provisioner repeats this check at configure and validates trust.
    state=/var/lib/opticbook4800
    if [ -L "$state" ] || { [ -e "$state" ] && [ ! -d "$state" ]; }; then
        echo 'OpticBook 4800: invalid state directory; resolve installation first.' >&2
        exit 1
    fi
    if [ -d "$state" ]; then
        old="$state/motion-trial.journal"
        if [ -e "$old" ] || [ -L "$old" ]; then
            if [ -L "$old" ] || [ ! -d "$old" ] ||
               [ -n "$(find "$old" -mindepth 1 -maxdepth 1 -print -quit)" ]; then
                echo 'OpticBook 4800: legacy records detected; resolve legacy state first.' >&2
                exit 1
            fi
        fi
        for old in "$state"/scan300-trial.journal* "$state"/motion-trial.trace* \
                   "$state"/scanner.log* "$state"/.scan-journal-*; do
            if [ -e "$old" ] || [ -L "$old" ]; then
                echo 'OpticBook 4800: legacy records detected; resolve legacy state first.' >&2
                exit 1
            fi
        done
    fi
    lock=/var/lib/opticbook4800/scanner.lock
    if [ -e "$lock" ] || [ -L "$lock" ]; then
        if [ ! -f "$lock" ] || [ -L "$lock" ]; then
            echo 'OpticBook 4800: invalid scanner lock; resolve installation first.' >&2
            exit 1
        fi
        if ! (flock -xn 9) 9<"$lock"; then
            echo 'OpticBook 4800: scanner lock busy; close frontends and wait for rest.' >&2
            exit 1
        fi
    fi
    ;;
esac

exit 0

%post
set -- configure
set -e

if [ "$1" = configure ]; then
    if ! getent group opticbook4800 >/dev/null; then
        groupadd --system opticbook4800
    fi
    gid=$(getent group opticbook4800 | cut -d: -f3)
    # The same provisioning code as the source installer: preserve the
    # trusted lock inode and diagnostics, and reject legacy/insecure state.
    python3 /usr/lib/opticbook4800/provision_scanner_state.py /var/lib/opticbook4800 "$gid"
    if command -v udevadm >/dev/null 2>&1; then
        # Reapply permissions to an already connected scanner, without a USB
        # reset or a device-wide trigger. All scanner clients must be closed.
        if ! udevadm control --reload-rules ||
           ! udevadm trigger --action=change --subsystem-match=usb \
                --attr-match=idVendor=07b3 --attr-match=idProduct=1301 --settle; then
            echo 'OpticBook 4800: could not refresh USB permissions; reconnect the scanner at rest after udev is running.' >&2
        fi
    fi
fi

exit 0

%preun
# Old-version cleanup during upgrade follows the new package preflight.
if [ "$1" -ne 0 ]; then exit 0; fi
set -- remove
set -e

# Keep the existing scanner lock, group and logs even on purge. Refuse
# removal/upgrade while a cooperating scanner client holds the lock.
case "$1" in
remove|upgrade|deconfigure)
    lock=/var/lib/opticbook4800/scanner.lock
    if [ -e "$lock" ] || [ -L "$lock" ]; then
        if [ ! -f "$lock" ] || [ -L "$lock" ]; then
            echo 'OpticBook 4800: invalid scanner lock; resolve installation first.' >&2
            exit 1
        fi
        if ! (flock -xn 9) 9<"$lock"; then
            echo 'OpticBook 4800: scanner lock busy; close frontends and wait for rest.' >&2
            exit 1
        fi
    fi
    ;;
esac

exit 0

%postun
# Old-version cleanup during upgrade follows the new package preflight.
if [ "$1" -ne 0 ]; then exit 0; fi
set -- remove
set -e

case "$1" in
remove|purge)
    if command -v udevadm >/dev/null 2>&1; then
        udevadm control --reload-rules ||
            echo 'OpticBook 4800: reload udev rules before reconnecting at rest.' >&2
    fi
    ;;
esac
# No automatic removal of the trusted state directory or scanner group.
exit 0

%files
%license LICENSE LICENSES/SANE-exception.txt
%{_libdir}/sane/libsane-opticbook4800.so.1
%config(noreplace) %{_sysconfdir}/sane.d/dll.d/opticbook4800
%{_prefix}/lib/udev/rules.d/70-opticbook4800.rules
%{_prefix}/lib/udev/rules.d/99-opticbook4800.rules
%dir %{_prefix}/lib/opticbook4800
%{_prefix}/lib/opticbook4800/provision_scanner_state.py
%{_mandir}/man5/sane-opticbook4800.5*
