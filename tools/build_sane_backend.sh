#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later

# Build the standalone SANE backend libsane-opticbook4800.so.1.
# Compilation only: this script never communicates with the scanner.
#
#   --simulation  synthetic GL845, failing libusb stubs: cannot reach any
#                 device (for tools/run_xsane_simulation.sh and the tests);
#   --hardware    the standard path (full-platen normal acquisitions
#                 physically exercised at 100/200/300/600/1200 dpi)
#                 (RGB or gray) with E1, LockPosition and successive scans,
#                 with HOME recovery. Asks [y/N] first.
#                 Includes the reviewed read-only front-panel sensors.
#   --hardware-package  identical hardware build for unattended packaging;
#                       compilation only, does not install or access USB.
#   Early cancellation is physically exercised in representative profiles.
#   First-block cancellation and restart physically exercised at 300 dpi.
set -euo pipefail
cd "$(dirname "$0")/.."
cxx=${CXX:-g++}

usage() {
    echo "Usage: ./tools/build_sane_backend.sh --simulation | --hardware | --hardware-package" >&2
}
if [[ $# -ne 1 ]]; then
    usage
    exit 2
fi

path_gates=(
    -DOPTICBOOK4800_ENABLE_HOME_RECOVERY_USB
    -DOPTICBOOK4800_ENABLE_SCAN300_USB
    -DOPTICBOOK4800_ENABLE_SCAN300_FULL_USB
    -DOPTICBOOK4800_ENABLE_LOCK_POSITION_USB
    -DOPTICBOOK4800_ENABLE_SUCCESSIVE_SCAN_USB
)
case "$1" in
    --simulation)
        out=build/simulation/libsane-opticbook4800.so.1
        mode_flags=(-DOPTICBOOK4800_SANE_BACKEND_SIMULATION -I tests/usb)
        mode_inputs=(tests/usb/libusb_failing_stubs.cpp)
        link=()
        ;;
    --hardware|--hardware-package)
        if [[ "$1" == --hardware ]]; then
            if [[ ! -t 0 ]]; then
                echo 'The hardware build asks for an interactive confirmation.' >&2
                exit 1
            fi
            echo 'HARDWARE build: an authorized SANE frontend (scanimage, XSane) will be'
            echo 'able to start full or selected-area RGB/gray scans at any integer 100..1200 dpi (E1, LockPosition,'
            echo 'calibration, scan, automatic return), plus material-first HOME recovery.'
            echo 'Standard recovery and shallow LockPosition were physically exercised on 25 November.'
            echo 'Custom resolution validation passed on 28 November; includes native button sensors.'
            echo 'Sensor queries read endpoint 0x83 between acquisitions; never start an acquisition.'
            echo 'Early cancellation is physically exercised in representative profiles.'
            echo '1200 dpi normal acquisitions are physically exercised;'
            echo '300-dpi first-block cancellation and restart are physically exercised.'
            echo 'Selected-area acquisition passed the comparative physical campaign; see docs/DEVELOPMENT.md.'
            echo 'Firmware standby and wake were physically exercised; see docs/DEVELOPMENT.md for scope and remaining edge cases.'
            if ! read -r -p 'Build the hardware backend? [y/N] ' answer ||
                [[ "${answer,,}" != 'y' && "${answer,,}" != 'yes' ]]; then
                echo 'Nothing built.' >&2
                exit 1
            fi
        fi
        pkg-config --exists libusb-1.0 || { echo 'libusb-1.0-0-dev is missing' >&2; exit 1; }
        out=build/libsane-opticbook4800.so.1
        mode_flags=(-DOPTICBOOK4800_ENABLE_SANE_BACKEND_USB)
        mode_inputs=()
        read -r -a link <<< "$(pkg-config --libs libusb-1.0)"
        ;;
    *)
        usage
        exit 2
        ;;
esac
# Package tooling supplies whitespace-separated compiler/linker options.
# No eval: flags are arguments, not shell commands. Retain the original
# interactive and simulation builds and keep the qualified -O1, PIC and
# no-LTO policy even when distribution flags contain a different -O level.
package_cpp=() package_cxx=() package_ld=() package_policy=()
if [[ "$1" == --hardware-package ]]; then
    read -r -a package_cpp <<< "${CPPFLAGS:-}"
    read -r -a package_cxx <<< "${CXXFLAGS:-}"
    read -r -a package_ld <<< "${LDFLAGS:-}"
    package_policy=(-fno-lto)
fi
printf '#include <sane/sane.h>\n' | "$cxx" "${package_cpp[@]}" "${package_cxx[@]}" -E -x c++ - >/dev/null 2>&1 ||
    { echo 'libsane-dev (SANE headers) is missing' >&2; exit 1; }

read -r -a sources <<< "$(python3 -c "
import sys; sys.path.insert(0, 'tools')
from opticbook4800_sources import SANE_SOURCES, SOURCES
print(' '.join(SANE_SOURCES + tuple('sane/backend/opticbook4800/' + s for s in SOURCES)))")"
mkdir -p "$(dirname "$out")"
# -O1 as in the documented trial-tool build that was physically validated
# (docs/DEVELOPMENT.md): the library must not differ from it by optimization.
# Warning flags do not change code generation.
# -Wl,--build-id writes the identifier that the scanner.log environment banner
# reports, so a log can be matched to the exact binary. OPTICBOOK4800_DEBUG_INFO=1
# adds -g (debug symbols for gdb/coredumpctl/addr2line); it does not change the
# generated code. See docs/DEVELOPMENT.md, "Diagnostics".
# Linux/ELF: keep process-local admission/incident provenance across SANE's
# exit/dlclose/reinit cycles. Previously GNU unique C++ exports incidentally
# pinned the DSO on glibc; make that lifetime explicit while hiding them.
# Explicit sane_exit still closes the handle, joins and releases all resources.
debug_flags=()
if [ "${OPTICBOOK4800_DEBUG_INFO:-0}" = 1 ]; then debug_flags=(-g); fi
warning_flags=()
if [ "${OPTICBOOK4800_WERROR:-0}" = 1 ]; then warning_flags=(-Werror); fi
"$cxx" "${package_cpp[@]}" "${package_cxx[@]}" "${package_ld[@]}" "${package_policy[@]}" -std=c++11 -Wall -Wextra "${warning_flags[@]}" -pedantic -O1 -fPIC -shared -fvisibility=hidden \
    -Wshadow -Wconversion -Wsign-conversion ${debug_flags[@]+"${debug_flags[@]}"} \
    "${path_gates[@]}" "${mode_flags[@]}" \
    "${mode_inputs[@]}" "${sources[@]}" -pthread "${link[@]}" -Wl,--no-undefined \
    -Wl,--version-script=sane/standalone/opticbook4800.exports -Wl,-z,nodelete \
    -Wl,--build-id -Wl,-soname,libsane-opticbook4800.so.1 -o "$out"
echo "Built $out"
