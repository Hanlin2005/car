"""Autonomous car on a Raspberry Pi with an Arduino Uno R3 (sketch_r3/sketch_r3.ino).
Run: python3 main.py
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


def main():
    modes.install_log()
    tuning.load()
    hardware.start()
    import web
    if config.MODE == "web":
        modes.run()
    threading.Thread(target=web.serve, name="web", daemon=True).start()
    try:
        while True:
            _app_loop()
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        modes.stop()
        hardware.shutdown()


if __name__ == "__main__":
    main()
