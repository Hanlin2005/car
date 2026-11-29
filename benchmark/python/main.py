"""Car Benchmark on the Arduino Uno Q.

Open http://<uno>:8080 (or http://car.local:8080). Set the PWM of each motor,
press Go, press Stop. Each run is timed and its encoder counts are recorded.
This is a separate app from the driving app: stop that one first.
"""

import threading
import time

import bench
import hardware
import web


def _app_loop():
    bench.tick()
    hardware.pump()
    time.sleep(0.05)


def main():
    from arduino.app_utils import App

    hardware.start()
    threading.Thread(target=web.serve, name="web", daemon=True).start()
    try:
        App.run(user_loop=_app_loop)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        hardware.stop()


if __name__ == "__main__":
    main()
