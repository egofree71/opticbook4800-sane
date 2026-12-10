#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later

# Install or update the standard OpticBook 4800 SANE backend.
#
#   ./tools/install_opticbook4800.sh [install] [options]
#   ./tools/install_opticbook4800.sh status
#
# Close all scanner frontends and wait for physical HOME/idle before updating.
# Run as the intended scanner user; sudo is used for administration only.
# Native read-only button sensors are always available in the standard library.
#
# Options:
#   --library FILE        install this prebuilt standard library
#   --sane-libdir DIR     SANE backend directory (default: detected)
# The standard installer does not migrate experimental installations.
# Retire legacy tools and competing scanner consumers before updating.
#
# Offline test hooks: OPTICBOOK4800_INSTALL_ROOT, OPTICBOOK4800_SUDO,
# OPTICBOOK4800_SYSTEMCTL, OPTICBOOK4800_APT_GET, OPTICBOOK4800_DPKG_QUERY, OPTICBOOK4800_RPM.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
root=${OPTICBOOK4800_INSTALL_ROOT:-}
if [[ -n "${OPTICBOOK4800_SUDO+set}" ]]; then
    read -r -a sudo_cmd <<< "$OPTICBOOK4800_SUDO"
elif (( EUID == 0 )); then
    sudo_cmd=()
else
    sudo_cmd=(sudo)
fi
read -r -a systemctl_cmd <<< "${OPTICBOOK4800_SYSTEMCTL:-systemctl}"
read -r -a apt_cmd <<< "${OPTICBOOK4800_APT_GET:-apt-get}"
read -r -a dpkg_query_cmd <<< "${OPTICBOOK4800_DPKG_QUERY:-dpkg-query}"

read -r -a rpm_cmd <<< "${OPTICBOOK4800_RPM:-rpm}"

readonly dll_entry="$root/etc/sane.d/dll.d/opticbook4800"
readonly scanner_state_dir="$root/var/lib/opticbook4800"
readonly scanner_group=opticbook4800
readonly uaccess_rule="$root/etc/udev/rules.d/70-opticbook4800.rules"
readonly udev_rule="$root/etc/udev/rules.d/99-opticbook4800.rules"
# Installed files belong to root; only an unprivileged offline test (prefix
# set, not root) keeps its own ownership.
own=(-o root -g root)
if [[ -n "$root" ]] && (( EUID != 0 )); then own=(); fi

say() { printf '%s\n' "$*"; }
fail() { printf 'install_opticbook4800: %s\n' "$*" >&2; exit 1; }
as_root() { "${sudo_cmd[@]}" "$@"; }

usage() {
    sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//' >&2
}

package_installed() {
    [[ "$("${dpkg_query_cmd[@]}" -W -f='${Status}' "$1" 2>/dev/null || true)" == *"install ok installed"* ]]
}

unit_state() {   # enabled | disabled | masked | not-found | ...
    local state
    state=$("${systemctl_cmd[@]}" is-enabled "$1" 2>/dev/null) || true
    printf '%s' "${state:-not-found}"
}

unit_active() {
    "${systemctl_cmd[@]}" is-active --quiet "$1" 2>/dev/null
}

# Install FILE as DEST (root, MODE) through a temporary file of DEST's
# directory and a rename: a running program keeps the old file intact.
install_file() {
    local mode=$1 file=$2 dest=$3 dir temporary
    dir=$(dirname -- "$dest")
    as_root install -d "${own[@]}" -m 755 "$dir"
    temporary="$dir/.$(basename -- "$dest").new"
    as_root install "${own[@]}" -m "$mode" "$file" "$temporary"
    as_root mv -f -T "$temporary" "$dest"
}

# Install generated CONTENT as DEST.
install_text() {
    local mode=$1 dest=$2 content=$3 tmp
    tmp=$(mktemp)
    printf '%s' "$content" > "$tmp"
    install_file "$mode" "$tmp" "$dest"
    rm -f "$tmp"
}

detect_sane_libdir() {
    local candidates=() dir
    for dir in "$root"/usr/lib/*/sane "$root"/usr/lib/sane "$root"/usr/lib64/sane \
               "$root"/usr/local/lib/sane; do
        compgen -G "$dir/libsane-*.so.1" > /dev/null && candidates+=("$dir")
    done
    (( ${#candidates[@]} == 1 )) ||
        fail "cannot choose the SANE backend directory (${candidates[*]:-none found}); use --sane-libdir"
    printf '%s' "${candidates[0]}"
}

report_leftovers() {
    local found=()
    local path
    for path in "$root/etc/scanbd/opticbook4800.conf" "$root/etc/scanbd/scanner.d/opticbook4800.conf"; do
        if [[ -e "$path" ]]; then found+=("$path"); fi
    done
    if [[ -f "$root/etc/scanbd/dll.conf" ]] && grep -qx 'opticbook4800' "$root/etc/scanbd/dll.conf"; then
        found+=("$root/etc/scanbd/dll.conf (line opticbook4800)")
    fi
    if (( ${#found[@]} )); then
        say "Note: manual-trial entries in the distribution's scanbd configuration (left unchanged):"
        printf '        %s\n' "${found[@]}"
    fi
    if unit_active scanbd.service; then
        say "Note: scanbd.service is active. If it polls this OpticBook, exclude the device"
        say "      from that external configuration before using a polling frontend."
    fi
}

cmd_status() {
    local diagnostic_home=${XDG_STATE_HOME:-}
    if [[ "$diagnostic_home" != /* ]]; then diagnostic_home="${HOME:-}/.local/state"; fi
    say "backend registration: $( [[ -f "$dll_entry" ]] && echo "$dll_entry" || echo 'absent')"
    say "scanner lock:         $scanner_state_dir/scanner.lock"
    say "diagnostics:          $scanner_state_dir/logs/scanner.log (group) or ${diagnostic_home}/opticbook4800/scanner.log (private)"
    say "session access rule:  $( [[ -f "$uaccess_rule" ]] && echo "$uaccess_rule" || echo 'absent')"
    say "USB access rule:      $( [[ -f "$udev_rule" ]] && echo "$udev_rule" || echo 'absent')"
    if [[ -z "$root" ]]; then
        say "scanner group:        $(getent group "$scanner_group" || echo 'not configured')"
        say "current groups:       $(id -Gn)"
    fi
    say "button sensors:       native SANE (installed standard library)"
    report_leftovers
}

cmd_install() {
    local library='' sane_libdir=''
    while (( $# )); do
        case "$1" in
            --library) library=${2:?}; shift ;;
            --sane-libdir) sane_libdir=${2:?}; shift ;;
            *) usage; exit 2 ;;
        esac
        shift
    done
    # A distribution package owns these same system files. Do not overwrite
    # them, including retained conffiles after a package removal.
    local package_status
    package_status=$("${dpkg_query_cmd[@]}" -W -f='${Status}' opticbook4800-sane 2>/dev/null || true)
    if [[ -n "$package_status" && "$package_status" != *" not-installed" ]]; then
        fail "opticbook4800-sane is managed by dpkg; use apt to update or purge it first"
    fi
    if command -v "${rpm_cmd[0]}" >/dev/null 2>&1 &&
       "${rpm_cmd[@]}" -q --quiet opticbook4800-sane; then
        fail "opticbook4800-sane is managed by RPM; use the package manager to update or remove it"
    fi
    local legacy_service=opticbook4800-buttons.service legacy_status
    legacy_status=$(unit_state "$legacy_service")
    if unit_active "$legacy_service" ||
       [[ "$legacy_status" == enabled || "$legacy_status" == enabled-runtime ]]; then
        fail "Retire $legacy_service at verified HOME/rest before installing"
    fi

    # 1. Distribution packages (Debian, Ubuntu, Linux Mint: apt).
    local wanted=(python3 sane-utils) missing=()
    [[ -z "$library" ]] && wanted+=(g++ pkg-config libusb-1.0-0-dev libsane-dev)
    for package in "${wanted[@]}"; do package_installed "$package" || missing+=("$package"); done
    if (( ${#missing[@]} )); then
        command -v "${apt_cmd[0]}" > /dev/null 2>&1 ||
            fail "missing packages: ${missing[*]} (apt-get not found: install them with your package manager)"
        say "Installing packages: ${missing[*]}"
        as_root env DEBIAN_FRONTEND=noninteractive "${apt_cmd[@]}" install -y "${missing[@]}"
    fi
    # 2. Backend library.
    if [[ -z "$library" ]]; then
        "$repo/tools/build_sane_backend.sh" --hardware
        library="$repo/build/libsane-opticbook4800.so.1"
    fi
    [[ -f "$library" ]] || fail "library $library not found"
    [[ -n "$sane_libdir" ]] || sane_libdir=$(detect_sane_libdir)
    [[ -d "$sane_libdir" ]] || fail "SANE backend directory $sane_libdir not found"

    # The lock inode is never replaced on reinstall.
    local gid
    local setup_flags=()
    if [[ -n "$root" ]]; then
        # Prefixed tests never alter host users, groups or USB rules.
        gid=$(id -g)
        setup_flags+=(--test-prefix)
    else
        if ! getent group "$scanner_group" >/dev/null; then
            as_root groupadd --system "$scanner_group"
        fi
        gid=$(getent group "$scanner_group" | cut -d: -f3)
        [[ "$gid" =~ ^[0-9]+$ ]] || fail "cannot determine scanner group"
    fi
    if [[ ! -d "$root/var/lib" ]]; then as_root install -d "${own[@]}" -m 755 "$root/var/lib"; fi
    as_root python3 "$repo/tools/provision_scanner_state.py" "$scanner_state_dir" "$gid" "${setup_flags[@]}"
    install_file 644 "$repo/sane/udev/70-opticbook4800.rules" "$uaccess_rule"
    install_file 644 "$repo/sane/udev/99-opticbook4800.rules" "$udev_rule"
    install_file 644 "$library" "$sane_libdir/libsane-opticbook4800.so.1"
    install_text 644 "$dll_entry" $'# OpticBook 4800 backend (tools/install_opticbook4800.sh)\nopticbook4800\n'
    if [[ -z "$root" ]] && command -v udevadm >/dev/null; then
        if ! as_root udevadm control --reload-rules ||
           ! as_root udevadm trigger --action=change --subsystem-match=usb \
                --attr-match=idVendor=07b3 --attr-match=idProduct=1301 --settle; then
            say "Could not refresh USB permissions; reconnect the scanner at rest after udev is running."
        fi
    fi
    say "Backend installed: $sane_libdir/libsane-opticbook4800.so.1 and $dll_entry"

    report_leftovers
    say "Done. Native SANE button sensors available to polling frontends."
}

command=${1:-install}
case "$command" in
    install) shift || true; cmd_install "$@" ;;
    --*) cmd_install "$@" ;;
    status) shift; (( $# == 0 )) || { usage; exit 2; }; cmd_status ;;
    -h|--help|help) usage ;;
    *) usage; exit 2 ;;
esac
