#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Scanner-free CI: a non-root build, then a new runtime-only container.
set -euo pipefail
component=opticbook4800-sane

case "${2:-}" in
    deb12) image=debian:12; family=deb ;;
    deb13) image=debian:13; family=deb ;;
    ubuntu24.04) image=ubuntu:24.04; family=deb ;;
    ubuntu26.04) image=ubuntu:26.04; family=deb ;;
    fc44) image=fedora:44; family=fedora ;;
    fc45) image=fedora:45; family=fedora ;;
    suse.tw) image=opensuse/tumbleweed:latest; family=suse ;;
    *) echo 'Expected a supported CI target.' >&2; exit 2 ;;
esac
target=$2

# Host side: no Docker socket, host USB, privileged mode or secrets in guests.
if [[ $1 == run ]]; then
    source=$(cd "$(dirname "$0")/.." && pwd)
    workspace=$(dirname "$source")
    output="$workspace/ci-output"
    mkdir "$output"
    docker pull --platform linux/amd64 "$image"
    image_id=$(docker image inspect --format '{{.Id}}' "$image")
    docker image inspect --format '{{json .RepoDigests}}' "$image" > "$output/container-image.txt"
    mounts=(--mount "type=bind,src=$source,dst=/source,readonly"
            --mount "type=bind,src=$output,dst=/output")
    docker run --rm --platform linux/amd64 "${mounts[@]}" "$image_id" \
        bash /source/tools/ci_packages.sh build "$target"
    # Fresh instance of the identical base image; no compilers or development
    # packages from the build can hide missing runtime dependencies.
    docker run --rm --platform linux/amd64 \
        --mount "type=bind,src=$source,dst=/source,readonly" \
        --mount "type=bind,src=$output,dst=/output,readonly" \
        "$image_id" bash /source/tools/ci_packages.sh smoke "$target"
    (cd "$output" && sha256sum --check SHA256SUMS)
    exit 0
fi

# Cross-install the exact reference artifact, never rebuild or edit it.
if [[ $1 == cross ]]; then
    source=$(cd "$(dirname "$0")/.." && pwd)
    output="$(dirname "$source")/original"
    (cd "$output" && sha256sum --strict --check SHA256SUMS)
    docker pull --platform linux/amd64 "$image"
    image_id=$(docker image inspect --format '{{.Id}}' "$image")
    docker image inspect --format '{{json .RepoDigests}}' "$image"
    if [[ $target == deb13 ]]; then
        # Preserve the full offline reference suite, in a separate container
        # so development dependencies cannot hide runtime dependency errors.
        docker run --rm --platform linux/amd64 \
            --mount "type=bind,src=$source,dst=/source,readonly" \
            "$image_id" bash /source/tools/ci_packages.sh check "$target"
    fi
    docker run --rm --platform linux/amd64 \
        --mount "type=bind,src=$source,dst=/source,readonly" \
        --mount "type=bind,src=$output,dst=/output,readonly" \
        "$image_id" bash /source/tools/ci_packages.sh smoke "$target"
    (cd "$output" && sha256sum --strict --check SHA256SUMS)
    exit 0
fi

[[ $(id -u) == 0 && -f /.dockerenv ]] || {
    echo 'The build, check and smoke phases must run inside a disposable Docker container.' >&2
    exit 1
}
# Never give a CI container access to the physical scanner.
[[ ! -e /dev/bus/usb ]] || { echo 'Unexpected USB device access' >&2; exit 1; }
export DEBIAN_FRONTEND=noninteractive
install_deps() {
    case $family in
        deb) apt-get update; apt-get install -y --no-install-recommends "$@" ;;
        fedora) dnf -y install "$@" ;;
        suse) zypper --non-interactive install --no-recommends "$@" ;;
    esac
}

# Native package builds and offline tests run as an ordinary account.
as_user() { runuser -u ciuser -- "$@"; }
make_user() { useradd -U -m -s /bin/bash ciuser; }

build_package() {
    cd /work/source
    case $family in
        deb)
            # Change only the disposable CI changelog, not the repository.
            local version
            version=$(dpkg-parsechangelog -S Version)
            as_user python3 - "$version" "$target" <<'PY'
from pathlib import Path
import sys
p = Path('debian/changelog')
text = p.read_text()
header, rest = text.split('\n', 1)
old = '(' + sys.argv[1] + ')'
assert header.count(old) == 1
p.write_text(header.replace(old, '(' + sys.argv[1] + '~' + sys.argv[2] + ')') + '\n' + rest)
PY
            as_user dpkg-buildpackage -b -us -uc -j2
            local packages=(/work/"${component}"_*_amd64.deb)
            ;;
        *)
            # Explicit target suffix, including Tumbleweed (which has no dist by default).
            printf '%%dist .%s\n' "$target" > /home/ciuser/.rpmmacros
            chown ciuser /home/ciuser/.rpmmacros
            as_user bash tools/build_rpm.sh
            local packages=(build/rpm/"${component}"-*".${target}.x86_64.rpm")
            ;;
    esac
    [[ ${#packages[@]} == 1 && -f ${packages[0]} ]]
    if [[ $family == deb ]]; then
        [[ $(dpkg-deb -f "${packages[0]}" Package) == "$component" ]]
        [[ $(dpkg-deb -f "${packages[0]}" Version) == *"~$target" ]]
        dpkg-deb -f "${packages[0]}" > /output/package-metadata.txt
    else
        [[ $(rpm -qp --queryformat '%{NAME}' "${packages[0]}") == "$component" ]]
        [[ $(rpm -qp --queryformat '%{RELEASE}' "${packages[0]}") == *".$target" ]]
        rpm -qpi "${packages[0]}" > /output/package-metadata.txt
    fi
    install -m 0644 "${packages[0]}" /output/
}

if [[ $1 == build || $1 == check ]]; then
    [[ $1 != check || $target == deb13 ]] || { echo "Offline check uses Debian 13." >&2; exit 2; }
    case $family in
        deb) install_deps git ca-certificates build-essential debhelper dpkg-dev pkg-config python3 util-linux passwd binutils libsane-dev libusb-1.0-0-dev sane-utils udev ;;
        fedora) install_deps git ca-certificates rpm-build gcc-c++ gcc make pkgconf-pkg-config python3 util-linux shadow-utils findutils coreutils binutils sane-backends-devel libusb1-devel cpio ;;
        suse) install_deps git ca-certificates rpm-build gcc-c++ gcc make pkg-config python3 util-linux shadow findutils coreutils binutils sane-backends-devel libusb-1_0-devel cpio ;;
    esac
    make_user
    mkdir -p /work/source
    cp -a /source/. /work/source/
    chown -R ciuser:ciuser /work
    cd /work/source
    # Packaging tests also run inside the native package recipes. Debian 13
    # runs every offline test, with system SANE available.
    if [[ $target == deb13 ]]; then
        udevadm verify --resolve-names=never sane/udev/*.rules
        as_user make test-full
        # The cross-UID lock fixture is skipped by the unprivileged suite.
        python3 -m unittest discover -s tests -p test_scan_journal.py -q
    fi
    if [[ $1 == check ]]; then exit 0; fi
    # Exercise the interlocks with the compilers producing release binaries.
    as_user make test-safety
    # Check out exactly the input commit (the RPM helper archives HEAD).
    as_user git rev-parse HEAD | tee /output/source-commit.txt
    cp /etc/os-release /output/build-os-release.txt
    g++ --version > /output/compiler.txt
    build_package
    # Inspect the actual package payload, not an unrelated local build.
    mkdir -p /tmp/payload
    if [[ $family == deb ]]; then
        dpkg-deb -x /output/"${component}"_*.deb /tmp/payload
    else
        (cd /tmp/payload && rpm2cpio /output/"${component}"-*.rpm | cpio -id --quiet)
    fi
    mapfile -t libraries < <(find /tmp/payload -type f -name libsane-opticbook4800.so.1)
    [[ ${#libraries[@]} == 1 ]]
    lib=${libraries[0]}
    readelf -d -n -l "$lib" > /output/backend-elf.txt
    nm -D --defined-only "$lib" > /output/backend-exports.txt
    grep -q NODELETE /output/backend-elf.txt
    grep -q 'Build ID:' /output/backend-elf.txt
    grep -q GNU_RELRO /output/backend-elf.txt
    diff -u <(sed -n 's/^[[:space:]]*\(sane_opticbook4800_[a-z_]*\);[[:space:]]*$/\1/p' sane/standalone/opticbook4800.exports | sort) \
        <(awk '{print $NF}' /output/backend-exports.txt | sort)
    if [[ $family == deb ]]; then
        (cd /output && sha256sum -- *.deb > SHA256SUMS)
    else
        (cd /output && sha256sum -- *.rpm > SHA256SUMS)
    fi
    exit 0
fi

[[ $1 == smoke ]] || { echo 'Expected run, cross, build, check or smoke.' >&2; exit 2; }
case $family in
    deb)
        apt-get update
        package=(/output/"${component}"_*_amd64.deb)
        install_package() { apt-get install -y "$@"; }
        reinstall_package() { apt-get install -y --reinstall "$@"; }
        remove_package() { dpkg --purge "$component"; }
        ;;
    fedora)
        package=(/output/"${component}"-*.x86_64.rpm)
        install_package() { dnf -y install "$@"; }
        # Fedora 45 enforces RPM signatures for direct installs. The CI-built
        # local RPM is unsigned and checked against SHA256SUMS before use.
        # Exempt only this reinstall; retain digest checks and scriptlets.
        reinstall_package() { rpm -U --replacepkgs --nosignature "$@"; }
        remove_package() { rpm -e "$component"; }
        ;;
    suse)
        package=(/output/"${component}"-*.x86_64.rpm)
        # Explicit exception for these unsigned internal CI artifacts only.
        install_package() { zypper --non-interactive install --allow-unsigned-rpm "$@"; }
        reinstall_package() { rpm -U --replacepkgs "$@"; }
        remove_package() { rpm -e "$component"; }
        ;;
esac
[[ ${#package[@]} == 1 && -f ${package[0]} ]]
(cd /output && sha256sum --check SHA256SUMS)
install_package "${package[0]}"
# Install test-account helpers only after the package dependency transaction.
case $family in
    deb) install_deps util-linux passwd ;;
    fedora) install_deps util-linux shadow-utils ;;
    suse) install_deps util-linux shadow ;;
esac
make_user
lock=/var/lib/opticbook4800/scanner.lock
state=$(dirname "$lock")
check_install() {
    [[ $(stat -c '%U:%G %a' "$lock") == 'root:opticbook4800 644' ]]
    [[ $(stat -c '%U:%G %a' "$state") == 'root:opticbook4800 755' ]]
    [[ $(stat -c '%U:%G %a' "$state/logs") == 'root:opticbook4800 2770' ]]
    [[ -f /usr/lib/udev/rules.d/70-opticbook4800.rules && -f /usr/lib/udev/rules.d/99-opticbook4800.rules ]]
    [[ ! -e /etc/udev/rules.d/70-opticbook4800.rules && ! -e /etc/udev/rules.d/99-opticbook4800.rules ]]
    grep -qx opticbook4800 /etc/sane.d/dll.d/opticbook4800
    if id -Gn ciuser | tr ' ' '\n' | grep -qx opticbook4800; then
        echo 'Unexpected dedicated group membership' >&2
        exit 1
    fi
    as_user env SANE_DEBUG_DLL=4 timeout 60s scanimage -L > /tmp/sane-loader.log 2>&1
    cat /tmp/sane-loader.log
    # scanimage -L alone may succeed even if a backend failed to load.
    grep -Eq 'init: backend .opticbook4800. is version [0-9]' /tmp/sane-loader.log
}
check_install
inode=$(stat -c '%d:%i' "$lock")
# Hold the real inode while trying a real removal.
# The parent holds a read-only descriptor so no helper can recreate it.
(
    flock -xn 9
    if remove_package > /tmp/refusal.log 2>&1; then
        cat /tmp/refusal.log
        echo 'Unexpected removal while the scanner lock was busy' >&2
        exit 1
    fi
    cat /tmp/refusal.log
    grep -q 'scanner lock busy' /tmp/refusal.log
) 9<"$lock"
reinstall_package "${package[0]}"
check_install
[[ $(stat -c '%d:%i' "$lock") == "$inode" ]]
remove_package
[[ $(stat -c '%d:%i' "$lock") == "$inode" ]]
[[ ! -e /etc/sane.d/dll.d/opticbook4800 ]]
install_package "${package[0]}"
check_install
[[ $(stat -c '%d:%i' "$lock") == "$inode" ]]
