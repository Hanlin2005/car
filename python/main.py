"""Autonomous car on a Raspberry Pi with direct GPIO motor control.
Run: python3 main.py
"""

import threading
import time

import config
import hardware
from lidar import lidar
import modes
import tuning
import vision


def _app_loop():
    hardware.pump(vision.camera_brightness())
    time.sleep(0.05)


def main():
    modes.install_log()
    tuning.load()
    hardware.start()
    try:
        lidar.start()
        import web
        if config.MODE == "web":
            modes.run()
        threading.Thread(target=web.serve, name="web", daemon=True).start()
        while True:
            _app_loop()
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        try:
            modes.stop()
        finally:
            try:
                hardware.shutdown()
            finally:
                lidar.stop()


if __name__ == "__main__":
    main()
