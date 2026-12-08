"""Straight-line test: drives forward a set distance with BOTH wheels at the
same fixed PWM duty. Nothing corrects it: no speed control and no steering. The
encoders are only read, to stop at the distance and to report how far each wheel
went, so any drift is the car's own (motors, slip, caster).

Run it from the web page: pick "Straight-line test", press Run.
"""

import time

import car_link
import config

TEST_DISTANCE = 100     # cm to drive before stopping
DUTY_PCT = 80.0         # PWM duty, percent, the same for both wheels (55 % no longer moves the car on the floor, 2026-12-06)
START_DELAY_S = 3.0     # time to put the car down before it moves
MAX_TIME_S = 10.0       # safety: stop after this long no matter what

_start_time = time.time()
_start_dist = None
_go_time = None
_done = False


def reset():
    """Start a fresh run (called each time the mode is started)."""
    global _start_time, _start_dist, _go_time, _done
    _start_time = time.time()
    _start_dist = None
    _go_time = None
    _done = False


def is_done():
    return _done


def loop():
    global _start_dist, _go_time, _done
    t = car_link.telemetry

    # Wait before moving
    if time.time() - _start_time < START_DELAY_S:
        time.sleep(0.1)
        return

    if _done:
        car_link.set_wheel_speeds(0.0, 0.0)
        time.sleep(0.5)
        return

    # Remember where the wheels were when the test started
    if _start_dist is None:
        _start_dist = (t["left_dist"], t["right_dist"])
        _go_time = time.time()
        print("Straight-line test: GO")

    left_dist = t["left_dist"] - _start_dist[0]
    right_dist = t["right_dist"] - _start_dist[1]
    travelled = (left_dist + right_dist) / 2

    # If one wheel has gone further, the car has turned: heading > 0 means turned left.
    # Only reported, never corrected.
    heading = (right_dist - left_dist) / config.WHEEL_BASE_CM

    elapsed = time.time() - _go_time

    # Encoders not counting? Stop instead of driving blind
    if elapsed > 1.5 and left_dist == 0 and right_dist == 0:
        car_link.set_wheel_speeds(0.0, 0.0)
        _done = True
        print("Straight-line test STOPPED: no encoder ticks. Check A/B, 3.3V and GND "
              "(pin numbers are in sketch_r3/pins.h).")
        return

    # A wheel counting backwards while driving forward would make the speed
    # control run away: stop as soon as it shows, and say which encoder to flip
    for side, dist in (("left", left_dist), ("right", right_dist)):
        if dist < -0.5:      # cm
            car_link.set_wheel_speeds(0.0, 0.0)
            _done = True
            flag = "INVERT_LEFT_ENCODER" if side == "left" else "INVERT_RIGHT_ENCODER"
            print(f"Straight-line test STOPPED: {side} encoder counts backwards - "
                  f"set {flag} to true in sketch_r3/pins.h")
            return

    timed_out = elapsed > MAX_TIME_S
    if travelled >= TEST_DISTANCE or t["estop"] or timed_out:
        car_link.set_wheel_speeds(0.0, 0.0)
        _done = True
        reason = "obstacle" if t["estop"] else "timeout" if timed_out else "distance reached"
        print(f"Straight-line test DONE ({reason}): "
              f"L={left_dist:.1f} cm  R={right_dist:.1f} cm  "
              f"diff={right_dist - left_dist:+.1f} cm  heading={heading:+.3f} rad")
        return

    # Same duty on both wheels, sent every cycle (the MCU stops if it goes quiet).
    car_link.set_duty(DUTY_PCT, DUTY_PCT)

    print(f"L={left_dist:.1f} R={right_dist:.1f} heading={heading:+.3f} "
          f"duty L={DUTY_PCT:.0f}% R={DUTY_PCT:.0f}%")
    time.sleep(1 / config.LOOP_HZ)
