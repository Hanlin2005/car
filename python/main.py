"""Autonomous car.

This program runs the camera, the lane logic, and the page at http://<host>:8080.
A microcontroller runs the motors and encoders:
  Raspberry Pi + Arduino Uno R3 (config.LINK = "serial"): sketch_r3/sketch_r3.ino.
      On the Pi:  python3 python/main.py        (see pi/README.md)
  Arduino Uno Q (config.LINK = "bridge"): sketch/sketch.ino, run from Arduino App Lab.
"""

import threading
import time

import config
import hardware
import modes
import tuning
import vision


def _app_loop():
    hardware.pump(vision.camera_brightness())
    time.sleep(0.05)


def _plain_loop(user_loop):
    """Stand-in for App.run() when not on the Uno Q."""
    while True:
        user_loop()


def main():
    App = None
    if config.LINK == "bridge":
        from arduino.app_utils import App

    modes.install_log()
    tuning.load()
    hardware.start()
    import web
    if config.MODE == "web":
        modes.run()
    threading.Thread(target=web.serve, name="web", daemon=True).start()
    try:
        if App is not None:
            App.run(user_loop=_app_loop)
        else:
            _plain_loop(_app_loop)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        modes.stop()
        hardware.shutdown()


if __name__ == "__main__":
    main()
