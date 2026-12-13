"""Getting the wheels moving from a standstill.

A stopped motor needs more duty to break loose than a turning one needs to
keep turning. Steering from rest therefore wound one side up while the car sat
still, then it lurched into a turn. So from rest both wheels get the SAME duty,
rising until the encoders see both of them move, and only then is the steering
eased in.
"""

import car_link
import config

STOPPED, RAMP, BLEND, RUN = "stopped", "ramp", "blend", "run"


class ObstacleThrottle:
    """Use measured speed to reduce motor duty as the available distance closes."""

    def __init__(self):
        self.duty = None

    def apply(self, cap, distance, speed, dt):
        if cap <= 0.0 or distance >= config.SLOW_DISTANCE_CM:
            self.duty = None
            return None

        creep_distance = 2.0 * config.ESTOP_DISTANCE_CM
        span = max(1.0, config.SLOW_DISTANCE_CM - creep_distance)
        room = max(0.0, min(1.0, (distance - creep_distance) / span))
        cruise = config.NOMINAL_SPEED_CMPS
        creep = min(16.0, cruise * config.SLOW_FRACTION)
        target = creep + (cruise - creep) * room
        # The launch floor removes nearly all slowdown at an 85% cruise duty.
        # Start lower and let wheel feedback raise duty if the motors bog down.
        if self.duty is None:
            self.duty = cap * (0.75 + 0.25 * room)
        floor = min(cap, max(config.DUTY_MIN_PCT, config.LEFT_DUTY_FLOOR_PCT, config.RIGHT_DUTY_FLOOR_PCT))
        elapsed = max(0.0, min(dt, 0.2))
        self.duty = max(floor, min(cap, self.duty + 2.5 * (target - speed) * elapsed))
        return self.duty


class BendPace:
    """Slow through a remembered bend, adding duty if the car stops moving forward."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.active = False
        self._exit_frames = 0
        self._lost_since = None
        self._lost_at = None
        self._reset_boost()

    def _reset_boost(self):
        self._boost = 0.0
        self._still = 0.0
        self._progress_at = None

    def update(self, following_path, exit_aligned, wheel_cm, now):
        """Return True when the car should stop short of an unconfirmed exit."""
        if following_path:
            self.active = True
            self._exit_frames = 0
            self._lost_since = self._lost_at = None
        elif self.active:
            self._exit_frames = self._exit_frames + 1 if exit_aligned else 0
            if self._exit_frames >= config.BEND_EXIT_FRAMES:
                self.reset()
            else:
                if self._lost_since is None:
                    self._lost_since, self._lost_at = now, wheel_cm
                distance = abs(wheel_cm - self._lost_at) if None not in (wheel_cm, self._lost_at) else 0.0
                return (distance >= config.BEND_RELOCK_MAX_CM
                        or now - self._lost_since >= config.BEND_RELOCK_TIMEOUT_S)
        return False

    def apply_duty(self, left, right, forward_cm, dt):
        if not self.active:
            return left, right
        base = config.BEND_DUTY_FRACTION * config.BASE_DUTY_PCT
        if forward_cm is None or max(left, right) <= 0.0:
            self._reset_boost()
        elif self._progress_at is None or forward_cm - self._progress_at >= config.STALL_MOVE_CM:
            # Keep the duty that got the car moving until the bend is over.
            self._progress_at, self._still = forward_cm, 0.0
        else:
            elapsed = max(0.0, min(dt, 0.2))
            self._still += elapsed
            if self._still >= config.STALL_DETECT_S:
                self._boost += config.STALL_BOOST_PCT_PER_S * elapsed

        top = config.DUTY_MAX_PCT
        base = min(base, top)
        self._boost = min(self._boost, top - base)
        return (min(left, base) + self._boost if left > 0.0 else left,
                min(right, base) + self._boost if right > 0.0 else right)


class Launcher:
    def __init__(self):
        self.encoders_ok = True    # False after a ramp that saw no movement: stop looking for stalls
        self.reset()

    def reset(self):
        self.state = STOPPED
        self.duty = 0.0
        self._time = 0.0           # time at the top of the ramp, or into the blend
        self._still = 0.0
        self._ref = None           # wheel distances when the ramp began / last movement

    @property
    def holding(self):
        """True while ramping: the steering is not reaching the wheels."""
        return self.state == RAMP

    def skip(self, telemetry):
        """Something else is driving the wheels: count them as moving."""
        self._start_blend(tuple(float(telemetry.get(k, 0.0)) for k in car_link.trusted_wheels()))
        self.state = RUN

    def apply(self, left, right, telemetry, dt):
        """The duty to send for the duty the steering asked for."""
        if not config.LAUNCH_ENABLED or (left == 0.0 and right == 0.0):
            self.reset()
            return left, right
        dt = max(0.0, min(dt, 0.2))
        dist = tuple(float(telemetry.get(k, 0.0)) for k in car_link.trusted_wheels())
        if not dist:                # no encoder is trusted: nothing to wait for
            self.skip(telemetry)
            return left, right
        if self.state == STOPPED:
            self._start_ramp(dist)

        if self.state == RAMP:
            moved = [abs(now - then) >= config.LAUNCH_MOVE_CM for now, then in zip(dist, self._ref)]
            if all(moved):
                self.encoders_ok = True
                self._start_blend(dist)
            else:
                top = max(config.LAUNCH_MAX_PCT, config.LAUNCH_START_PCT)
                self.duty = min(top, self.duty + config.LAUNCH_RAMP_PCT_PER_S * dt)
                if self.duty >= top:
                    self._time += dt
                    if self._time >= config.LAUNCH_GIVE_UP_S:
                        self.encoders_ok = False
                        moved_cm = ", ".join(f"{k[:-5]} {now - then:+.1f} cm"
                                             for k, now, then in zip(car_link.trusted_wheels(), dist, self._ref))
                        print(f"Launch: the trusted encoders did not see the wheels move ({moved_cm}). "
                              "Steering anyway.")
                        self._start_blend(dist)
            if self.state == RAMP:
                return self.duty, self.duty

        # Moving. Both wheels frozen for a while means it stalled: ramp again.
        # 2026-12-10: with STALL_BOOST on, StallBoost pushes harder instead (dropping back to the ramp's
        # start made a stuck car hesitate at 25-35% before building up again).
        if max(abs(now - then) for now, then in zip(dist, self._ref)) > 0.05:
            self._ref, self._still = dist, 0.0
        else:
            self._still += dt
            if self.encoders_ok and self._still >= config.LAUNCH_STALL_S and not getattr(config, "STALL_BOOST", 0):
                self._start_ramp(dist)
                return self.duty, self.duty

        if self.state == BLEND:
            self._time += dt
            share = min(1.0, self._time / max(config.LAUNCH_BLEND_S, 1e-3))
            if share >= 1.0:
                self.state = RUN
            return (self.duty + share * (left - self.duty),
                    self.duty + share * (right - self.duty))
        return left, right

    def _start_ramp(self, dist):
        self.state = RAMP
        # 2026-12-10 (user): never start below the least driving duty (80%), then climb until it moves.
        self.duty = max(config.LAUNCH_START_PCT, getattr(config, "MOVE_DUTY_MIN_PCT", 0.0))
        self._time = self._still = 0.0
        self._ref = dist

    def _start_blend(self, dist):
        self.state = BLEND
        self._time = self._still = 0.0
        self._ref = dist


class StallBoost:
    """2026-12-10 (user): while driving, never send less than MOVE_DUTY_MIN_PCT, and if the wheels stop
    turning, raise the duty gradually until they move again (up to DUTY_MAX_PCT). Works everywhere:
    near a box, in a sharp pass and in a turn, where the old stall check was skipped or capped (run
    22:44: 8 s at full lock and 74% without moving, then the lane-change timeout stopped it)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.boost = 0.0
        self._still = 0.0
        self._ref = None
        self.active = False

    def apply(self, left, right, telemetry, dt):
        if left <= 0.0 and right <= 0.0:
            self.reset()
            return left, right
        floor = getattr(config, "MOVE_DUTY_MIN_PCT", 0.0)
        left = max(left, floor) if left > 0.0 else left
        right = max(right, floor) if right > 0.0 else right
        if not getattr(config, "STALL_BOOST", 0):
            return left, right
        dt = max(0.0, min(dt, 0.2))
        dist = tuple(float(telemetry.get(k, 0.0)) for k in car_link.trusted_wheels())
        if not dist:
            return left, right
        if self._ref is None:
            self._ref = dist
        if max(abs(now - then) for now, then in zip(dist, self._ref)) >= config.STALL_MOVE_CM:
            # moving: keep the push for a moment, then ease it off slowly
            self._ref, self._still = dist, 0.0
            self.boost = max(0.0, self.boost - config.STALL_BOOST_DECAY_PCT_PER_S * dt)
            if self.active and self.boost <= 0.0:
                self.active = False
        else:
            self._still += dt
            if self._still >= config.STALL_DETECT_S:
                if not self.active:
                    print(f"Wheels not turning for {self._still:.1f} s: raising the power until they do.")
                self.active = True
                self.boost += config.STALL_BOOST_PCT_PER_S * dt
        top = config.DUTY_MAX_PCT
        self.boost = min(self.boost, max(0.0, top - max(left, right)))   # never more than it takes to reach the top
        return (min(top, left + self.boost) if left > 0.0 else left,
                min(top, right + self.boost) if right > 0.0 else right)
