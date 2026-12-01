"""Autonomous car on the Arduino Uno Q: lane following with a PID.

The Linux side runs this program and the page at http://<uno>:8080.
The microcontroller runs sketch/sketch.ino (motors, lamps, obstacle stop).
Open this folder in Arduino App Lab and run it there.
"""

import threading
import time

import hardware


def _app_loop():
    hardware.pump()
    time.sleep(0.05)


def main():
    from arduino.app_utils import App
    import drive
    import web

    hardware.start()
    threading.Thread(target=web.serve, name="web", daemon=True).start()
    try:
        App.run(user_loop=_app_loop)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        drive.stop()
        hardware.shutdown()


if __name__ == "__main__":
    main()
