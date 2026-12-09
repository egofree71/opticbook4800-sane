#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later

# Native SANE diagnostics must be visible before the next acquisition.
set -euo pipefail
exec stdbuf -oL -eL python3 "$(dirname "$0")/validate_opticbook4800.py" "$@"
