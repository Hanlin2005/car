#!/bin/sh
# Run this ON the Raspberry Pi, once. It installs what the car and steering apps need and turns on
# I2C (gyro, distance and light sensors) and the serial port (lidar). Needs sudo and a reboot after.
set -eu
sudo apt-get update
sudo apt-get install -y python3-lgpio python3-opencv python3-numpy python3-serial python3-smbus2 python3-venv python3-pip i2c-tools
# Python packages Debian does not carry, in a virtual environment that can also see the apt ones.
python3 -m venv --system-site-packages "$HOME/carenv"
# One at a time, so one package failing does not take the others with it.
"$HOME/carenv/bin/pip" install adafruit-circuitpython-bno08x || echo "THE GYRO LIBRARY DID NOT INSTALL (see above)."
"$HOME/carenv/bin/pip" install vl53l1x || echo "The distance sensor library did not install; that sensor reads nothing."
sudo raspi-config nonint do_i2c 0          # I2C on
sudo raspi-config nonint do_serial_hw 0    # serial port on
sudo raspi-config nonint do_serial_cons 1  # serial console off
echo "Done. Reboot now:  sudo reboot"
echo "Run an app with:  ~/carenv/bin/python main.py   (from its python/ folder for the car, its own folder for steering)"
