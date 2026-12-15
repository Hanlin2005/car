#!/usr/bin/env bash
# Run from the repo root on Raspberry Pi OS.
set -euo pipefail

sudo apt-get update
sudo apt-get install -y python3-opencv python3-numpy python3-lgpio python3-serial python3-picamera2 v4l-utils
sudo usermod -aG gpio,video,dialout "$USER"

echo "Log out and back in for GPIO permissions. See pi/README.md for wiring and first checks."
