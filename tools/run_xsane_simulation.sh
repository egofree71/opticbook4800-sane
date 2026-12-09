#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later

# Run XSane (or another SANE frontend) against the SIMULATION backend.
# No scanner is involved: the backend has failing libusb stubs and a
# synthetic GL845; only this backend is loaded (private dll.conf), with a
# private journal in a temporary directory. Nothing is installed.
#
#   ./tools/run_xsane_simulation.sh            -> xsane
#   ./tools/run_xsane_simulation.sh scanimage -L
set -euo pipefail
cd "$(dirname "$0")/.."
lib=build/simulation/libsane-opticbook4800.so.1
if [[ ! -f "$lib" ]]; then
    ./tools/build_sane_backend.sh --simulation
fi
work=$(mktemp -d /tmp/opticbook4800-sim.XXXXXX)
mkdir -m 700 "$work/state"
printf 'opticbook4800\n' > "$work/dll.conf"
echo "Simulation diagnostics: $work/state/scanner.log" >&2
if [[ $# -eq 0 ]]; then
    set -- xsane opticbook4800:opticbook4800
fi
SANE_CONFIG_DIR="$work" LD_LIBRARY_PATH="$PWD/build/simulation" \
    OPTICBOOK4800_SIM_STATE_DIR="$work/state" "$@"
