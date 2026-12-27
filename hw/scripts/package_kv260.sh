#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/../.." && pwd)"
app=nightcross_kv260
cd "$root/build/kv260"
rm -rf firmware
mkdir firmware

printf 'all: { %s.bit }\n' "$app" > "$app.bif"
bootgen -image "$app.bif" -arch zynqmp -process_bitstream bin -w
mv "$app.bit.bin" firmware/
dtc -@ -O dtb -o "firmware/$app.dtbo" "$root/hw/kv260/$app.dts"
echo '{ "shell_type": "XRT_FLAT", "num_slots": "1" }' > firmware/shell.json
ls -l firmware
