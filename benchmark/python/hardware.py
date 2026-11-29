"""Link to the benchmark sketch: commands out (Go, hold, Stop), telemetry in."""

import threading
import time

_lock = threading.Lock()
_Bridge = None
_hold = None             # (left_pct, right_pct) while a run is going; pump() repeats it as a keep-alive

telemetry = {
    "running": False,      # a run is in progress on the chip
    "run_ms": 0.0,         # Go -> Stop on the chip's own clock (frozen after the stop)
    "timed_out": False,    # the last run ended because Python went quiet
    "speed_left": 0.0,     # cm/s, signed, 100 ms average
    "speed_right": 0.0,
    "ticks_left": 0.0,     # signed ticks since the last Go (keeps counting while coasting)
    "ticks_right": 0.0,
    "stop_ticks_left": 0.0,   # ticks at the moment the run ended
    "stop_ticks_right": 0.0,
    "t_a": 0.0,            # when the last two messages arrived (monotonic)
    "t_b": 0.0,
}


def _on_a(running, run_ms, timed_out, speed_left, speed_right):
    with _lock:
        telemetry["running"] = bool(running)
        telemetry["run_ms"] = float(run_ms)
        telemetry["timed_out"] = bool(timed_out)
        telemetry["speed_left"] = float(speed_left)
        telemetry["speed_right"] = float(speed_right)
        telemetry["t_a"] = time.monotonic()


def _on_b(ticks_left, ticks_right, stop_ticks_left, stop_ticks_right):
    with _lock:
        telemetry["ticks_left"] = float(ticks_left)
        telemetry["ticks_right"] = float(ticks_right)
        telemetry["stop_ticks_left"] = float(stop_ticks_left)
        telemetry["stop_ticks_right"] = float(stop_ticks_right)
        telemetry["t_b"] = time.monotonic()


def snapshot():
    with _lock:
        return dict(telemetry)


def alive():
    """True if the chip has reported in the last second."""
    with _lock:
        return time.monotonic() - telemetry["t_a"] < 1.0


def start():
    global _Bridge
    try:
        from arduino.app_utils import Bridge
    except ImportError:
        raise SystemExit("This folder runs on the Arduino Uno Q, inside Arduino App Lab.")
    _Bridge = Bridge
    Bridge.provide("bench_a", _on_a)
    Bridge.provide("bench_b", _on_b)
    print("Car Benchmark: waiting for the microcontroller.")


def go(left_pct, right_pct, fast=False, hf=False):
    global _hold
    with _lock:
        _hold = (float(left_pct), float(right_pct))
    if _Bridge is not None:
        _Bridge.notify("bench_go", float(left_pct), float(right_pct), 1.0 if fast else 0.0, 1.0 if hf else 0.0)


def stop():
    global _hold
    with _lock:
        _hold = None
    if _Bridge is not None:
        _Bridge.notify("bench_stop")


def reset():
    if _Bridge is not None:
        _Bridge.notify("bench_reset")


def pump():
    """Call every ~50 ms: repeats the duties so the chip knows Python is still there."""
    with _lock:
        hold = _hold
    if hold is not None and _Bridge is not None:
        _Bridge.notify("bench_hold", hold[0], hold[1])
