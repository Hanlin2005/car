"""One benchmark run = press Go, press Stop.

Go resets the encoder counters on the chip and starts both motors at the PWM
percentages you set. Stop (or an auto-stop) coasts them. The chip times the run
from Go to Stop on its own clock, records the ticks at that instant, and keeps
counting while the car coasts, so each run has:

  time_s              Go -> Stop
  ticks at stop       what the encoders counted while the motors were on
  ticks final         the total after the car rolled to a halt
  real distance       typed in afterwards, measured with a tape (start to where it stopped)

From those: the average encoder speed during the run, the slip factor
(real distance / encoder distance, per wheel), the real speed, and the
effective cm per tick of each wheel.
"""

import csv
import io
import os
import threading
import time

import config
import hardware

_lock = threading.RLock()
runs = []                 # finished runs, oldest first
_current = None           # the run in progress (starting / running / settling), or None
_next_id = 1
_last_seen = time.monotonic()     # when the web page last asked for the state
_session = time.strftime("%Y%m%d-%H%M%S")
_note = ""                # message for the page (why the last run ended early, errors)


def touch():
    global _last_seen
    _last_seen = time.monotonic()


def _csv_path():
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "runs")
    os.makedirs(base, exist_ok=True)
    return os.path.join(base, f"bench-{_session}.csv")


def derive(run):
    """The run's recorded numbers plus everything computed from them."""
    cpt = config.CM_PER_TICK
    d = dict(run)
    t = d["time_s"]
    for side in ("l", "r"):
        d[f"enc_run_{side}"] = d[f"ticks_stop_{side}"] * cpt
        d[f"enc_final_{side}"] = d[f"ticks_final_{side}"] * cpt
        d[f"enc_speed_{side}"] = d[f"enc_run_{side}"] / t if t > 0 else None
    real = d.get("real_cm")
    d["real_over_time"] = real / t if (real and t > 0) else None
    for side in ("l", "r"):
        ef = d[f"enc_final_{side}"]
        d[f"slip_{side}"] = real / ef if (real and ef > 0) else None
        tf = d[f"ticks_final_{side}"]
        d[f"cm_per_tick_{side}"] = real / tf if (real and tf > 0) else None
    ef_mean = 0.5 * (d["enc_final_l"] + d["enc_final_r"])
    sp = [v for v in (d["enc_speed_l"], d["enc_speed_r"]) if v is not None]
    d["enc_speed"] = sum(sp) / len(sp) if sp else None
    d["slip"] = real / ef_mean if (real and ef_mean > 0) else None
    d["real_speed"] = d["slip"] * d["enc_speed"] if (d["slip"] and d["enc_speed"]) else None
    return d


CSV_COLUMNS = ["id", "when", "left_pct", "right_pct", "time_s",
               "ticks_stop_l", "ticks_stop_r", "ticks_final_l", "ticks_final_r",
               "enc_run_l", "enc_run_r", "enc_final_l", "enc_final_r",
               "enc_speed_l", "enc_speed_r", "real_cm", "real_over_time",
               "slip_l", "slip_r", "real_speed", "cm_per_tick_l", "cm_per_tick_r",
               "ended_by", "battery_v", "style"]


def csv_text():
    out = io.StringIO()
    w = csv.writer(out)
    w.writerow(CSV_COLUMNS)
    with _lock:
        for run in runs:
            d = derive(run)
            w.writerow(["" if d.get(c) is None else (round(d[c], 4) if isinstance(d[c], float) else d[c])
                        for c in CSV_COLUMNS])
    return out.getvalue()


def _save():
    try:
        with open(_csv_path(), "w") as f:
            f.write(csv_text())
    except OSError as exc:
        print(f"Could not save the runs file: {exc}")


def _clamp_pct(v):
    v = float(v)
    if v != v or v < 0 or v > 100:
        raise ValueError("PWM must be a number from 0 to 100")
    return v


def go(left_pct, right_pct, max_time_s=None, stop_cm=None, fast=False, hf=False):
    """Start a run. Raises ValueError (message for the page) if it cannot start."""
    global _current, _note
    left, right = _clamp_pct(left_pct), _clamp_pct(right_pct)
    if left == 0 and right == 0:
        raise ValueError("Both motors are at 0%: nothing to run")
    max_time = float(max_time_s) if max_time_s not in (None, "") else config.MAX_TIME_DEFAULT_S
    if not (0.2 <= max_time <= 60):
        raise ValueError("Auto-stop time must be between 0.2 and 60 s")
    stop_dist = float(stop_cm) if stop_cm not in (None, "", 0) else None
    with _lock:
        if _current is not None:
            raise ValueError("A run is already in progress")
        if not hardware.alive():
            raise ValueError("The microcontroller is not answering")
        _note = ""
        _current = {"phase": "starting", "go_at": time.monotonic(), "left_pct": left,
                    "right_pct": right, "max_time": max_time, "stop_cm": stop_dist,
                    "stop_reason": None, "stop_sent": False, "fast": bool(fast), "hf": bool(hf)}
    hardware.go(left, right, bool(fast), bool(hf))


def stop(reason="stop"):
    """Stop the run now (the Stop button, Space, or an auto-stop)."""
    with _lock:
        c = _current
        if c is not None and c["phase"] in ("starting", "running") and not c["stop_sent"]:
            c["stop_reason"] = reason
            c["stop_sent"] = True
    hardware.stop()


def tick():
    """Call every ~50 ms from the app loop."""
    global _current, _next_id, _note
    with _lock:
        c = _current
        if c is None:
            return
        t = hardware.snapshot()
        now = time.monotonic()

        if c["phase"] == "starting":
            if t["running"]:
                c["phase"] = "running"
            elif c["stop_sent"] or now - c["go_at"] > 1.5:
                hardware.stop()
                _note = "The run did not start (no answer from the microcontroller)."
                _current = None
                return

        if c["phase"] == "running":
            if t["running"]:
                if now - _last_seen > config.PAGE_LOST_S:
                    stop("page lost")
                elif t["run_ms"] / 1000.0 >= c["max_time"]:
                    stop("auto-stop (time limit)")
                elif c["stop_cm"] and 0.5 * (t["ticks_left"] + t["ticks_right"]) * config.CM_PER_TICK >= c["stop_cm"]:
                    stop("auto-stop (distance)")
            elif t["t_b"] >= t["t_a"]:
                # The run ended on the chip, and the message with the ticks at the stop
                # has arrived after the one that says it ended.
                c["phase"] = "settling"
                c["settle_t0"] = now
                c["still_since"] = None
                c["time_s"] = t["run_ms"] / 1000.0
                c["ticks_stop_l"] = t["stop_ticks_left"]
                c["ticks_stop_r"] = t["stop_ticks_right"]
                c["ended_by"] = c["stop_reason"] or ("lost contact" if t["timed_out"] else "stop")
            return

        if c["phase"] == "settling":
            still = abs(t["speed_left"]) < config.SETTLE_SPEED_CMPS and abs(t["speed_right"]) < config.SETTLE_SPEED_CMPS
            if still:
                c["still_since"] = c["still_since"] or now
            else:
                c["still_since"] = None
            done = (c["still_since"] is not None and now - c["still_since"] >= config.SETTLE_HOLD_S) \
                or now - c["settle_t0"] > config.SETTLE_MAX_S
            if done:
                run = {"id": _next_id, "when": time.strftime("%H:%M:%S"),
                       "left_pct": c["left_pct"], "right_pct": c["right_pct"],
                       "time_s": c["time_s"],
                       "ticks_stop_l": c["ticks_stop_l"], "ticks_stop_r": c["ticks_stop_r"],
                       "ticks_final_l": t["ticks_left"], "ticks_final_r": t["ticks_right"],
                       "real_cm": None, "ended_by": c["ended_by"], "battery_v": None,
                       "style": ("fast decay" if c["fast"] else "slow decay") + (", 20 kHz" if c["hf"] else ", 500 Hz")}
                _next_id += 1
                runs.append(run)
                _current = None
                _save()


def set_real(run_id, cm):
    with _lock:
        for run in runs:
            if run["id"] == int(run_id):
                run["real_cm"] = None if cm in (None, "") else float(cm)
                _save()
                return True
    return False


def set_battery(run_id, volts):
    with _lock:
        for run in runs:
            if run["id"] == int(run_id):
                run["battery_v"] = None if volts in (None, "") else float(volts)
                _save()
                return True
    return False


def delete(run_id):
    with _lock:
        runs[:] = [r for r in runs if r["id"] != int(run_id)]
        _save()


def clear():
    with _lock:
        runs.clear()
        _save()


def state():
    t = hardware.snapshot()
    with _lock:
        c = _current
        phase = c["phase"] if c else "idle"
        cpt = config.CM_PER_TICK
        return {
            "mcu": hardware.alive(),
            "phase": phase,
            "running": phase in ("starting", "running"),
            "elapsed_s": t["run_ms"] / 1000.0,
            "left_cm": t["ticks_left"] * cpt,
            "right_cm": t["ticks_right"] * cpt,
            "speed_left": t["speed_left"],
            "speed_right": t["speed_right"],
            "cm_per_tick": cpt,
            "max_time_default": config.MAX_TIME_DEFAULT_S,
            "note": _note,
            "runs": [derive(r) for r in runs],
        }
