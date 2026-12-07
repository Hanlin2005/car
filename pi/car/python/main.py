"""Autonomous car on a Raspberry Pi.

This program drives the motors and reads the encoders and sensors (mcu.py, pins in pins.py),
and serves the page at http://<pi>:8080. Run it with:  python3 main.py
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


def _run_forever(user_loop):
    while True:
        user_loop()


def main():
    modes.install_log()
    tuning.load()
    hardware.start()
    import web
    if config.MODE == "web":
        modes.run()
    threading.Thread(target=web.serve, name="web", daemon=True).start()
    try:
        _run_forever(_app_loop)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        modes.stop()
        hardware.shutdown()


if __name__ == "__main__":
    main()
