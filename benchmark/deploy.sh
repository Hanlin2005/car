#!/bin/sh
# Copy the Car Benchmark app to the Uno Q. Usage: benchmark/deploy.sh [user@host]
set -e
here="$(cd "$(dirname "$0")" && pwd)"
target="${1:-arduino@car.local}"
cp "$here/../sketch/pins.h" "$here/sketch/pins.h"
# Replace the code but never the recorded runs (runs/ on the board).
ssh "$target" 'mkdir -p ~/ArduinoApps/car-benchmark && cd ~/ArduinoApps/car-benchmark && rm -rf python sketch app.yaml README.md'
scp -r "$here"/app.yaml "$here"/README.md "$here"/python "$here"/sketch "$target":ArduinoApps/car-benchmark/
echo "Copied. Stop the car app, then start Car Benchmark (arduino-app-cli app start user:car-benchmark)."
