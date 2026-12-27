#!/usr/bin/env bash
set -euo pipefail

app=nightcross_kv260
here="$(cd "$(dirname "$0")" && pwd)"
if [ -d "$here/firmware" ]; then
    install -d "/lib/firmware/xilinx/$app"
    install -m 644 "$here"/firmware/* "/lib/firmware/xilinx/$app/"
fi
xmutil unloadapp || true
xmutil loadapp "$app"
sleep 1
cat /sys/class/fpga_manager/fpga0/state
