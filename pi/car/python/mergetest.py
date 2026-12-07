"""Merge test: a scripted lane change (and back) with a report card.

Runs inside the lane-following loop (modes._run_drive with script=MergeTest).
The car first centres itself in its lane, then the script presses Left or
Right for it, exactly as the page buttons or obstacle avoidance would, and
measures the change:

  time       request -> planner says the change is done
  heading    largest |heading| the camera saw during the change
  overshoot  largest |offset| in the new lane after the change was declared
             done (how far it swung past the new centre)
  centre     how long after "done" the car sat centred (within 4 cm, under
             0.10 rad) for half a second

With "out and back" it settles, then changes back and measures that leg too.
The report prints both legs and a verdict, plus the Merge slider value used,
so the slider can be adjusted and the test re-run. AUTO_AVOID is off while
the test runs so an obstacle cannot interfere.
"""

import math

import config
from planner import CHANGE_LANE, FOLLOW_LANE, SLOW, STOP

SETTLE_S = 1.0           # centred this long before (each) change
CENTRED_CM = 2.54
CENTRED_HEADING = 0.10
CENTRE_HOLD_S = 0.5      # after a change: centred this long = settled
CENTRE_TIMEOUT_S = 6.0   # give up waiting to settle after this long
WAIT_AVAILABLE_S = 5.0   # give the planner this long to offer the direction

# Verdict thresholds
OK_HEADING = 0.35        # rad (~20 deg); more than this and the car swings through the lane
OK_OVERSHOOT_CM = 3.81
OK_CENTRE_S = 2.0


def _centred(lane):
    return (lane is not None and abs(lane.offset) < CENTRED_CM
            and abs(lane.heading) < CENTRED_HEADING)


class MergeTest:
    def __init__(self, direction="right", out_and_back=True, stop_at_done=False):
        # direction=None: passive. Never presses a button, never ends the
        # run; just measures every lane change the planner makes and prints
        # the leg line with its verdict (Lane following uses this).
        self.passive = direction is None
        self.direction = direction if direction in ("left", "right") else "right"
        self.out_and_back = bool(out_and_back)
        self.stop_at_done = bool(stop_at_done)   # end the run the moment the planner says done
        self.legs = []
        self.finished = False
        self.status = "waiting to start"
        self._phase = "settle"
        self._since = None
        self._wait_since = None
        self._leg = None
        self._next_dir = self.direction

    # ----- hooks called by modes._run_drive -----

    def request(self, now, planner, lane):
        """Return 'left'/'right' to press that button this tick, else None."""
        if self.passive or self.finished or self._phase != "settle":
            return None
        if planner.state not in (FOLLOW_LANE, SLOW):
            self._since = None
            return None
        if not _centred(lane):
            self._since = None
            self.status = f"centring before the {self._next_dir} change"
            return None
        if self._since is None:
            self._since = now
        if now - self._since < SETTLE_S:
            return None
        available = planner.left_available if self._next_dir == "left" else planner.right_available
        if not available:
            if self._wait_since is None:
                self._wait_since = now
                print(f"Merge test: {self._next_dir} is not available from lane "
                      f"{planner.lane_index} yet (edge of the course, or lane not confirmed); waiting.")
            self.status = f"waiting for {self._next_dir} to be available"
            if now - self._wait_since > WAIT_AVAILABLE_S:
                print(f"Merge test: {self._next_dir} never became available from lane "
                      f"{planner.lane_index}. Move the car to a lane with a free lane on that side.")
                self._finish()
            return None
        sign = -1 if self._next_dir == "left" else 1
        self._leg = {
            "dir": self._next_dir, "t0": now, "from": planner.lane_index,
            "to": planner.lane_index + sign, "max_heading": 0.0, "overshoot": 0.0,
            "done_t": None, "centred_t": None, "ok_lane": None, "failed": None,
        }
        self._phase = "changing"
        self._since = None
        self.status = f"changing {self._next_dir}"
        print(f"Merge test: changing {self._next_dir} from lane {planner.lane_index} "
              f"(Merge {config.MERGE_SHARPNESS:.1f}x, speed {config.CRUISE_SPEED:.0f} cm/s)")
        return self._next_dir

    def observe(self, now, planner, lane, follower, left, right):
        """Called every tick after the planner and controller ran."""
        if self.passive and self._leg is None:
            if planner.state != CHANGE_LANE or planner.change_direction is None:
                return
            sign = -1 if planner.change_direction == "left" else 1
            self._leg = {
                "dir": planner.change_direction, "t0": now, "from": planner.lane_index,
                "to": planner.lane_index + sign, "max_heading": 0.0, "overshoot": 0.0,
                "done_t": None, "centred_t": None, "ok_lane": None, "failed": None,
            }
            self._phase = "changing"
            self._since = None
        if self.finished or self._leg is None:
            return
        leg = self._leg
        if self._phase == "changing":
            if lane is not None:
                leg["max_heading"] = max(leg["max_heading"], abs(lane.heading))
            if planner.state == CHANGE_LANE:
                return
            if planner.state == STOP:
                leg["failed"] = "the planner gave up (timeout) and stopped"
                print(f"Merge test: {leg['dir']} change failed: {leg['failed']}")
                self._end_leg()
                return
            # The planner declared the change done.
            leg["done_t"] = now
            leg["ok_lane"] = planner.lane_index == leg["to"]
            if self.stop_at_done:
                # Freeze here: where the car sits on the floor is where the merge ended,
                # before the follower centres it any further.
                cam = ("camera: no lane" if lane is None
                       else f"camera {lane.offset:+.1f} cm from the centre of lane {lane.lane_index}")
                print(f"Merge test: STOPPED at done after {now - leg['t0']:.1f} s | planner lane "
                      f"{planner.lane_index} | {cam} | pose {follower.pose.x:+.1f} cm. "
                      "Measure the car on the floor now.")
                self.status = (f"stopped at merge done: lane {planner.lane_index}, {cam}, "
                               f"pose {follower.pose.x:+.1f} cm")
                self.out_and_back = False
                self._end_leg()
                return
            self._phase = "centring"
            self._since = None
            self.status = f"settling in lane {planner.lane_index}"
            return

        if self._phase == "centring":
            if planner.state == STOP:
                leg["failed"] = "stopped while settling"
                self._end_leg()
                return
            if lane is not None:
                leg["overshoot"] = max(leg["overshoot"], abs(lane.offset))
            if _centred(lane):
                if self._since is None:
                    self._since = now
                elif now - self._since >= CENTRE_HOLD_S:
                    leg["centred_t"] = self._since
                    self._end_leg()
                    return
            else:
                self._since = None
            if now - leg["done_t"] > CENTRE_TIMEOUT_S:
                leg["failed"] = f"never settled within {CENTRE_TIMEOUT_S:.0f} s"
                self._end_leg()

    # ----- bookkeeping -----

    def _end_leg(self):
        leg = self._leg
        self.legs.append(leg)
        self._leg = None
        self._print_leg(leg)
        if self.passive:
            problems = self._leg_verdict(leg)
            print("Merge check: " + ("clean" if not problems else "; ".join(problems))
                  + f" (Merge {config.MERGE_SHARPNESS:.1f}x)")
            self._phase = "settle"
            self._since = None
            return
        if leg["failed"] is None and self.out_and_back and len(self.legs) == 1:
            self._next_dir = "left" if leg["dir"] == "right" else "right"
            self._phase = "settle"
            self._since = None
            self._wait_since = None
            self.status = "settling before coming back"
            return
        self._finish()

    def _finish(self):
        self.finished = True
        self._phase = "done"
        self._report()

    @staticmethod
    def _leg_verdict(leg):
        problems = []
        if leg["failed"]:
            problems.append(leg["failed"])
        if leg["ok_lane"] is False:
            problems.append("ended in the wrong lane")
        if leg["max_heading"] > OK_HEADING:
            problems.append(f"heading {math.degrees(leg['max_heading']):.0f} deg (swung too hard: lower Merge)")
        if leg["overshoot"] > OK_OVERSHOOT_CM:
            problems.append(f"overshoot {leg['overshoot']:.0f} cm (lower Merge)")
        if leg["done_t"] is not None and leg["centred_t"] is not None \
                and leg["centred_t"] - leg["done_t"] > OK_CENTRE_S:
            problems.append(f"took {leg['centred_t'] - leg['done_t']:.1f} s to centre")
        return problems

    def _print_leg(self, leg):
        dur = "---" if leg["done_t"] is None else f"{leg['done_t'] - leg['t0']:.1f} s"
        centre = "---" if leg["centred_t"] is None or leg["done_t"] is None \
            else f"{leg['centred_t'] - leg['done_t']:.1f} s"
        lane_txt = "?" if leg["ok_lane"] is None else ("yes" if leg["ok_lane"] else "NO")
        print(f"Merge test: {leg['dir']:>5} lane {leg['from']}->{leg['to']} | "
              f"time {dur} | max heading {math.degrees(leg['max_heading']):.0f} deg | "
              f"overshoot {leg['overshoot']:.0f} cm | centred after {centre} | "
              f"right lane: {lane_txt}")

    def _report(self):
        print("=== Merge test results ===")
        print(f"Merge {config.MERGE_SHARPNESS:.1f}x, speed {config.CRUISE_SPEED:.0f} cm/s, "
              f"gain {config.VISION_GAIN:.1f}x, ramp {config.LANE_CHANGE_RAMP_S / max(config.MERGE_SHARPNESS, 0.1):.2f} s")
        if not self.legs:
            print("No lane change was made.")
            self.status = "no change made"
            return
        all_ok = True
        for leg in self.legs:
            problems = self._leg_verdict(leg)
            if problems:
                all_ok = False
                print(f"  {leg['dir']}: " + "; ".join(problems))
            else:
                print(f"  {leg['dir']}: clean")
        if all_ok:
            print("Verdict: PASS. Both legs clean." if len(self.legs) > 1 else "Verdict: PASS.")
            self.status = "PASS"
        else:
            slow = any(l["done_t"] is not None and l["done_t"] - l["t0"] > 3.0 for l in self.legs)
            hard = any(l["max_heading"] > OK_HEADING or l["overshoot"] > OK_OVERSHOOT_CM for l in self.legs)
            hint = ""
            if hard and not slow:
                hint = " Try a lower Merge value."
            elif slow and not hard:
                hint = " Try a higher Merge value."
            print("Verdict: needs work." + hint)
            self.status = "needs work"
