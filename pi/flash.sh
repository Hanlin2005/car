#!/usr/bin/env bash
# Compile sketch_r3 and upload it to the Uno R3 on the first /dev/ttyACM*.
# Stop main.py first: two programs cannot hold the serial port.
set -euo pipefail
cd "$(dirname "$0")/.."
PORT="${1:-$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -1)}"
[ -n "$PORT" ] || { echo "No Uno found on /dev/ttyACM* or /dev/ttyUSB*"; exit 1; }
arduino-cli compile --fqbn arduino:avr:uno sketch_r3
arduino-cli upload --fqbn arduino:avr:uno -p "$PORT" sketch_r3
echo "Uploaded to $PORT. Watch it:  python3 -m serial.tools.miniterm $PORT 115200"
