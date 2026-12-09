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
        if max(abs(now - then) for now, then in zip(dist, self._ref)) > 0.05:
            self._ref, self._still = dist, 0.0
        else:
            self._still += dt
            if self.encoders_ok and self._still >= config.LAUNCH_STALL_S:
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
        self.duty = config.LAUNCH_START_PCT
        self._time = self._still = 0.0
        self._ref = dist

    def _start_blend(self, dist):
        self.state = BLEND
        self._time = self._still = 0.0
        self._ref = dist
