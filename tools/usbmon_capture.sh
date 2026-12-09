#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later

# Private Linux usbmon capture of the OpticBook 4800 (07b3:1301) bus.
#
# This script NEVER talks to the scanner: it only loads the usbmon module,
# reads /sys to find the bus, and starts/stops a packet capture of what the
# driver under test sends. The capture can contain scanned images: it is
# PRIVATE (mode 0600, directory 0700) and must never be added to the
# repository or to a published archive.
#
#   sudo ./tools/usbmon_capture.sh start <directory>   # e.g. /path/to/captures
#   ... run the scan / XSane ...
#   sudo ./tools/usbmon_capture.sh stop
#   sudo ./tools/usbmon_capture.sh status
#
# Requires tcpdump (apt install tcpdump) or dumpcap (apt install wireshark-common).
set -euo pipefail

readonly PIDFILE=/run/opticbook4800-usbmon.pid
readonly INFOFILE=/run/opticbook4800-usbmon.file

usage() {
    echo "Usage: $0 start <directory> | stop | status" >&2
    exit 2
}

need_root() {
    if [[ $(id -u) -ne 0 ]]; then
        echo 'usbmon capture requires root (sudo).' >&2
        exit 1
    fi
}

find_bus() {
    local dev bus=""
    for dev in /sys/bus/usb/devices/*; do
        [[ -r $dev/idVendor && -r $dev/idProduct ]] || continue
        if [[ $(<"$dev/idVendor") == 07b3 && $(<"$dev/idProduct") == 1301 ]]; then
            if [[ -n $bus ]]; then
                echo 'More than one 07b3:1301 device found; refusing to guess.' >&2
                exit 1
            fi
            bus=$(<"$dev/busnum")
            echo "OpticBook 4800 found: bus $bus, device $(<"$dev/devnum")" >&2
        fi
    done
    if [[ -z $bus ]]; then
        echo 'No 07b3:1301 device found (power on and plug in the scanner first).' >&2
        exit 1
    fi
    echo "$bus"
}

running_pid() {
    [[ -r $PIDFILE ]] || return 1
    local pid
    pid=$(<"$PIDFILE")
    [[ $pid =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null && echo "$pid"
}

start() {
    local dir=$1 bus iface file tool
    need_root
    if running_pid >/dev/null; then
        echo "A capture is already running (pid $(running_pid)); stop it first." >&2
        exit 1
    fi
    [[ -d $dir ]] || { echo "Directory $dir does not exist." >&2; exit 1; }
    bus=$(find_bus)
    modprobe usbmon
    iface=usbmon$bus
    umask 077
    mkdir -p "$dir/usbmon"
    chmod 0700 "$dir/usbmon"
    file="$dir/usbmon/opticbook4800-$(date +%Y%m%d-%H%M%S)-bus$bus.pcap"
    if command -v dumpcap >/dev/null; then
        tool=(dumpcap -q -i "$iface" -s 0 -F pcap -w "$file")
    elif command -v tcpdump >/dev/null; then
        tool=(tcpdump -q -i "$iface" -s 0 -U -w "$file")
    else
        echo 'Neither dumpcap nor tcpdump is installed.' >&2
        exit 1
    fi
    "${tool[@]}" >/dev/null 2>"$file.log" &
    echo $! > "$PIDFILE"
    echo "$file" > "$INFOFILE"
    sleep 1
    if ! running_pid >/dev/null; then
        echo "Capture did not start; see $file.log" >&2
        rm -f "$PIDFILE"
        exit 1
    fi
    echo "Capturing $iface (all devices on bus $bus) to $file"
    echo "PRIVATE file: it may contain scanned images. Never commit or publish it."
}

stop() {
    local pid file
    need_root
    if ! pid=$(running_pid); then
        echo 'No capture running.' >&2
        rm -f "$PIDFILE"
        exit 1
    fi
    kill -INT "$pid"
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.5
    done
    rm -f "$PIDFILE"
    file=$(cat "$INFOFILE" 2>/dev/null || true)
    rm -f "$INFOFILE"
    if [[ -n $file && -f $file ]]; then
        chmod 0600 "$file"
        echo "Capture stopped: $file ($(stat -c %s "$file") bytes)"
        echo 'Open it in Wireshark; STALLs: usb.urb_status == -32 ; scanner only: usb.idVendor/devnum filter.'
    else
        echo 'Capture stopped.'
    fi
}

status() {
    local pid
    if pid=$(running_pid); then
        echo "Capture running (pid $pid) to $(cat "$INFOFILE" 2>/dev/null)"
    else
        echo 'No capture running.'
    fi
}

case "${1:-}" in
    start) [[ $# -eq 2 ]] || usage; start "$2" ;;
    stop) [[ $# -eq 1 ]] || usage; stop ;;
    status) [[ $# -eq 1 ]] || usage; status ;;
    *) usage ;;
esac
