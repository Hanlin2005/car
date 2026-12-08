#!/usr/bin/env bash
# One-time setup on the Raspberry Pi 4 (Raspberry Pi OS Bookworm, 64-bit).
# Run from the repo root:  bash pi/setup.sh
set -euo pipefail

sudo apt-get update
sudo apt-get install -y python3-opencv python3-numpy python3-serial v4l-utils curl

# arduino-cli to compile and upload sketch_r3 to the Uno R3 from the Pi.
if ! command -v arduino-cli >/dev/null; then
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=/usr/local/bin sudo sh
fi
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib install "VL53L1X" "BH1750" "SparkFun BNO080 Cortex Based IMU"

# BNO085 on the Pi: Blinka + the Adafruit driver (system Python, hence the flag).
sudo apt-get install -y python3-pip i2c-tools
sudo pip3 install --break-system-packages adafruit-circuitpython-bno08x adafruit-extended-bus

# Software I2C on GPIO 23 (SDA) / GPIO 24 (SCL) as /dev/i2c-3: the BNO085 stretches the
# clock, which the Pi's hardware I2C does not tolerate.
CFG=/boot/firmware/config.txt; [ -f "$CFG" ] || CFG=/boot/config.txt
if ! grep -q "^dtoverlay=i2c-gpio,bus=3" "$CFG"; then
  echo "dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24,i2c_gpio_delay_us=2" | sudo tee -a "$CFG" >/dev/null
  echo "Added the i2c-gpio overlay to $CFG: reboot before using the IMU."
fi

# Let the current user open the serial port and I2C without sudo (log out and in once).
sudo usermod -aG dialout,video,i2c "$USER"

echo
echo "Done. Reboot once (i2c-gpio overlay), then:"
echo "  i2cdetect -y 3            # the BNO085 should show at 4a"
echo "  bash pi/flash.sh          # compile + upload sketch_r3 to the Uno"
echo "  python3 python/main.py    # run the car; page at http://<pi-ip>:8080"
