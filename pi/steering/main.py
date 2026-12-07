"""Servo Car Test on a Raspberry Pi: two rear drive motors, steering servo and camera, from a web page.

Run with:  python3 main.py   Then open http://<pi>:8080. Hold the space bar to run the back wheels. The servo gets
no signal until you press "Enable servo" on the page.
"""

import threading
import time

import config
import imu
import web
from camera import Camera


def camera_loop():
    camera = Camera()
    web.camera_state["ok"] = camera.ok
    if not camera.ok:
        return
    import cv2
    next_frame = 0.0
    last_frame = time.monotonic()
    while camera.ok:
        frame = camera.read()
        if frame is None:
            if time.monotonic() - last_frame > 2.0:
                web.camera_state["ok"] = False        # the page shows the camera as lost until it is back
            continue
        last_frame = time.monotonic()
        web.camera_state["ok"] = True
        if time.monotonic() < next_frame:
            continue
        next_frame = time.monotonic() + 1.0 / config.STREAM_FPS
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with web.frame_ready:
                web.camera_state.update(ok=True, jpeg=jpeg.tobytes(), t=time.monotonic(),
                                        seq=web.camera_state["seq"] + 1)
                web.frame_ready.notify_all()
    web.camera_state["ok"] = False


def on_state(servo_enabled, servo_us, servo_target_us, drive, wheels=(0, 0), differential=False):
    web.mcu.update(t=time.monotonic(), servo_enabled=bool(servo_enabled), servo_us=int(servo_us),
                   servo_target_us=int(servo_target_us), drive=int(drive),
                   left=int(wheels[0]), right=int(wheels[1]), differential=bool(differential))


def pump(bridge):
    """Send the user's servo requests, once each, and keep the motor command fresh."""
    while not web.servo_commands.empty():
        method, args = web.servo_commands.get()
        print(method, *args)
        bridge.notify(method, *args)
    bridge.notify("set_differential", web.differential_on())
    bridge.notify("set_drive", web.drive_duty())
    time.sleep(0.05)


def main():
    from board import Board
    board = Board(on_state)           # claims the motor pins; the servo pin stays untouched
    board.start()
    threading.Thread(target=web.serve, name="web", daemon=True).start()
    threading.Thread(target=camera_loop, name="camera", daemon=True).start()
    imu.start()
    print(f"Servo Car Test page on port {config.WEB_PORT}. The servo gets no signal until enabled.")
    try:
        while True:
            pump(board)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        board.close()


if __name__ == "__main__":
    main()
