"""90 degree corners: see one coming, remember where it is, turn it on the gyro.

The camera cannot see the floor right in front of the car, so by the time the
car is at a corner the corner is out of view. So:

  find()      looks at the tape on the floor and reports a corner ahead: how far
              it is, which way it goes, and where the car sits on the tape before it.
  CornerTurn  remembers that sighting and drives it from memory:
                approach  hold the lane (wheel distance + gyro) up to the turn point
                turn      rotate until the gyro says the corner is done
                exit      go straight until the camera has the new lane again
              Any tape still in view on the way corrects the remembered position.

Floor frame as everywhere else: x right, z ahead of the camera, cm.
x = car right of the lane center, theta + = nose right, turn rate + = left,
direction +1 = right-hand corner, -1 = left-hand corner.
"""

import math
from dataclasses import dataclass

import config


@dataclass
class CornerSight:
    distance_cm: float   # from the camera to where the tape starts to bend
    direction: int       # +1 right, -1 left
    offset: float = None   # car right of lane center, from the straight tape before the bend
    heading: float = None  # nose right of the lane, same source


# ----- seeing it -----

def find(cv2, np, mask, roi_top, width, height, pose):
    """CornerSight for the nearest corner in a tape mask (the lane ROI), or None.

    Each connected piece of tape that reaches the bottom of the view is mapped to
    the floor. A straight line is fitted to its nearest part; a corner is where
    the rest of it leaves that line sideways, far enough and at a steep enough angle.
    """
    focal, tilt, cam_h = pose
    grown = cv2.dilate(mask, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(grown)
    rows, cols = np.nonzero(mask)
    if len(rows) == 0:
        return None
    owner = labels[rows, cols]
    a = (cols - width / 2) / focal
    b = (rows + roi_top - height / 2) / focal
    s, c = math.sin(tilt), math.cos(tilt)
    down = b * c + s
    ground = down > 0.03
    owner, a, b, down = owner[ground], a[ground], b[ground], down[ground]
    k = cam_h / down
    xs, zs = a * k, (c - b * s) * k
    nearest = cam_h * (c - s * ((height - 1 - height / 2) / focal)) / (((height - 1 - height / 2) / focal) * c + s)

    found = []
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < config.CORNER_MIN_PIXELS:
            continue
        pick = (owner == label) & (zs > 0) & (zs <= config.CORNER_RANGE_CM) & (np.abs(xs) <= 50)
        if np.count_nonzero(pick) < 30:
            continue
        x, z = xs[pick], zs[pick]
        z0 = float(z.min())
        if z0 > nearest + config.CORNER_NEAR_GAP_CM:
            continue                       # does not reach the near edge of the view
        near = z <= z0 + config.CORNER_FIT_CM
        if np.count_nonzero(near) < 15 or float(np.ptp(z[near])) < 0.6 * config.CORNER_FIT_CM:
            continue
        slope, start = np.polyfit(z[near], x[near], 1)
        if abs(slope) > 0.8 or abs(start + slope * z0) > 1.3 * config.LANE_WIDTH_CM:
            continue                       # not a boundary running along the car
        dev = x - (start + slope * z)      # sideways departure from the straight part
        far = np.abs(dev) >= config.CORNER_ONSET_CM
        if np.count_nonzero(far) < 15:
            continue
        direction = 1 if float(np.median(dev[far])) > 0 else -1
        far &= dev * direction > 0
        if np.count_nonzero(far) < 15:
            continue
        if float(np.percentile(dev[far] * direction, 95)) < config.CORNER_MIN_DEV_CM:
            continue
        # Direction the departing part runs, against the straight part.
        points = np.stack([x[far], z[far]], axis=1)
        points = points - points.mean(axis=0)
        _, vectors = np.linalg.eigh(points.T @ points)
        vx, vz = vectors[:, -1]
        if vx * direction < 0:
            vx, vz = -vx, -vz
        angle = (math.atan2(vx, vz) - math.atan(slope)) * direction
        if angle < math.radians(config.CORNER_MIN_ANGLE_DEG):
            continue
        onset = float(np.percentile(z[far], 5))
        found.append((direction, onset, float(slope), float(start)))

    if not found or len({f[0] for f in found}) != 1:
        return None
    direction = found[0][0]
    heading = -math.atan(sum(f[2] for f in found) / len(found))
    centers = []
    for _d, _onset, slope, start in found:
        side = 1 if start > 0 else -1      # which side of the car this tape is on
        centers.append((start - side * 0.5 * config.LANE_WIDTH_CM * math.hypot(1.0, slope)) * math.cos(heading))
    offset = -sum(centers) / len(centers)
    # The inside tape has the sharp corner, so its distance is the better one.
    inner = [f for f in found if f[3] * direction > 0]
    onset = min(f[1] for f in (inner or found))
    return CornerSight(onset, direction, offset, heading)


# ----- driving it -----

APPROACH, TURN, EXIT = "approach", "turn", "exit"


class CornerTurn:
    def __init__(self):
        self.phase = None
        self.direction = 0
        self.to_turn = 0.0       # cm left before the rotation starts
        self.turned = 0.0        # rad rotated toward the corner since the turn began
        self.target = 0.0        # rad to rotate
        self.x = 0.0             # remembered position and heading in the lane
        self.theta = 0.0
        self.message = ""        # why the last corner ended
        self.failed = False      # gave up: the car must stay stopped
        self._seen = []          # recent sightings while waiting to be sure
        self._missed = 0
        self._odom = 0.0         # cm driven, from the encoders
        self._enc = None
        self._enc_still = 0.0
        self._cooldown_until = 0.0
        self._clear()

    def _clear(self):
        self._phase_time = 0.0
        self._phase_start = 0.0
        self._no_gyro = 0.0
        self._good = 0
        self._integral = 0.0

    def hold_turn(self):
        """The wheels are not obeying the steering (starting from rest): build nothing up."""
        self._integral = 0.0

    @property
    def active(self):
        return self.phase is not None

    @property
    def status(self):
        if self.phase == APPROACH:
            return f"corner {self._side()}: turning in {max(0.0, self.to_turn):.0f} cm"
        if self.phase == TURN:
            return (f"corner {self._side()}: turned {math.degrees(self.turned):.0f}"
                    f" of {math.degrees(self.target):.0f} deg")
        if self.phase == EXIT:
            return f"corner {self._side()}: looking for the new lane"
        return ""

    def _side(self):
        return "right" if self.direction > 0 else "left"

    def _distance(self, telemetry, moving, dt):
        """cm driven this tick: the encoders, or an assumed speed if they stay frozen."""
        try:
            enc = 0.5 * (float(telemetry["left_dist"]) + float(telemetry["right_dist"]))
        except (KeyError, TypeError, ValueError):
            enc = None
        step = 0.0
        if enc is not None and self._enc is not None and abs(enc - self._enc) < 30:
            step = enc - self._enc
        self._enc = enc
        if not moving or abs(step) > 1e-3:
            self._enc_still = 0.0
        else:
            self._enc_still += dt
            if self._enc_still > config.CORNER_ENCODER_TIMEOUT_S:
                step = config.CORNER_ASSUMED_SPEED_CMPS * dt
        self._odom += step
        return step

    def update(self, lane, telemetry, rate, source, dt, base_duty, moving, allowed, steer):
        """One control tick. Returns (left, right) duty while a corner is being
        driven, else None.

        rate / source: turn rate (+ = left) and where it came from. moving: the
        wheels were commanded last tick. allowed: a new corner may start now.
        base_duty: 0 pauses the corner (obstacle, e-stop). steer(wanted_rate,
        rate, base, dt) -> (left, right) is the normal turn-rate loop.
        """
        dt = max(0.0, min(dt, 0.2))
        step = self._distance(telemetry, moving, dt)
        gyro = source == "imu" and rate is not None
        sight = None if lane is None else lane.corner

        if not self.active:
            if self.failed:
                return 0.0, 0.0
            if not (allowed and gyro and config.CORNER_TURN) or self._odom < self._cooldown_until:
                self._seen = []
                return None
            if not self._confirm(sight):
                return None

        if base_duty <= 0.0:
            return 0.0, 0.0              # paused: keep the memory
        if not gyro:
            self._no_gyro += dt
            if self._no_gyro > config.CORNER_GYRO_TIMEOUT_S:
                return self._fail("lost the gyro")
            rate = 0.0
        else:
            self._no_gyro = 0.0
        self._phase_time += dt

        # Dead reckoning: this is the memory.
        self.theta -= rate * dt
        self.x += step * math.sin(self.theta)

        if self.phase == APPROACH:
            self.to_turn -= step
            if sight is not None and sight.direction == self.direction \
                    and sight.distance_cm >= config.CORNER_REFINE_MIN_CM:
                fresh = self._to_turn_from(sight)
                if abs(fresh - self.to_turn) < config.CORNER_MATCH_CM:
                    self.to_turn += 0.3 * (fresh - self.to_turn)
                    self._correct(sight.offset, sight.heading, 0.2)
            if self.to_turn > 0.0:
                if self._phase_time > config.CORNER_APPROACH_TIMEOUT_S:
                    return self._fail("never reached the turn point")
                return self._hold_lane(rate, min(base_duty, config.CORNER_DUTY_PCT), dt, steer)
            self._next(TURN)
            self.turned = 0.0
            self._integral = 0.0
            self.target = math.radians(config.CORNER_ANGLE_DEG) - self.direction * self.theta

        if self.phase == TURN:
            if gyro:
                self.turned += -self.direction * rate * dt
            got = -self.direction * rate
            left_to_go = self.target - self.turned
            if left_to_go - max(0.0, got) * config.CORNER_COAST_S > 0.0:
                if self._phase_time > config.CORNER_TURN_TIMEOUT_S:
                    return self._fail("turn did not finish")
                return self._rotate(left_to_go, got, dt)
            # Now measured against the new lane.
            self.theta = self.direction * (self.turned - self.target)
            self.x = 0.0
            self._next(EXIT)

        # EXIT
        if lane is not None:
            both = lane.left_lane_exists and lane.right_lane_exists
            plausible = abs(lane.heading - self.theta) < config.CORNER_EXIT_HEADING
            if plausible:
                self._correct(lane.offset, lane.heading, 0.4 if both else 0.15)
            if both and plausible and abs(lane.offset) < config.CORNER_EXIT_OFFSET_CM:
                self._good += 1
            else:
                self._good = 0
        else:
            self._good = 0
        if self._good >= config.CORNER_EXIT_FRAMES:
            self._finish("new lane found")
            return None
        if self._odom - self._phase_start > config.CORNER_EXIT_MAX_CM:
            return self._fail("no lane after the turn")
        return self._hold_lane(rate, min(base_duty, config.CORNER_DUTY_PCT), dt, steer)

    def _confirm(self, sight):
        """Start a corner once several sightings agree. A few missed frames between them are fine."""
        if sight is None or sight.distance_cm > config.CORNER_ARM_CM:
            self._missed += 1
            if self._missed > config.CORNER_MISS_FRAMES:
                self._seen = []
            return False
        self._missed = 0
        if self._seen:
            last, at = self._seen[-1]
            expected = last.distance_cm - (self._odom - at)
            if sight.direction != last.direction or abs(sight.distance_cm - expected) > config.CORNER_MATCH_CM:
                self._seen = []
        self._seen.append((sight, self._odom))
        if len(self._seen) < config.CORNER_CONFIRM_FRAMES:
            return False
        estimates = sorted(s.distance_cm - (self._odom - at) for s, at in self._seen)
        middle = estimates[len(estimates) // 2]
        self.direction = sight.direction
        self.x = sorted(s.offset for s, _ in self._seen)[len(self._seen) // 2]
        self.theta = sorted(s.heading for s, _ in self._seen)[len(self._seen) // 2]
        self.to_turn = self._to_turn_from(CornerSight(middle, self.direction))
        self._seen = []
        self._clear()
        self.phase = APPROACH
        self._phase_start = self._odom
        print(f"Corner {self._side()} seen {middle:.0f} cm ahead; turning in {self.to_turn:.0f} cm "
              f"(x {self.x:+.1f} cm, heading {self.theta:+.2f})")
        return True

    @staticmethod
    def _to_turn_from(sight):
        # The new lane's center is half a lane past the inside corner. A turn of
        # radius R has to start R before that, measured at the axle.
        return (sight.distance_cm + config.CORNER_CAMERA_TO_AXLE_CM
                + 0.5 * config.LANE_WIDTH_CM - config.CORNER_RADIUS_CM)

    def _correct(self, offset, heading, blend):
        if offset is None or heading is None or abs(heading - self.theta) > config.CORNER_EXIT_HEADING:
            return
        self.x += blend * (offset - self.x)
        self.theta += blend * (heading - self.theta)

    def _hold_lane(self, rate, duty, dt, steer):
        wanted = config.CORNER_HEADING_GAIN * self.theta + config.CORNER_OFFSET_GAIN * self.x
        wanted = max(-config.MAX_OMEGA, min(config.MAX_OMEGA, wanted))
        return steer(wanted, rate, duty, dt)

    def _rotate(self, left_to_go, got, dt):
        """Duty for the rotation. The inside wheel may reverse: at 0 % it only
        coasts, and the car barely turns."""
        wanted = min(config.CORNER_RATE, max(config.CORNER_MIN_RATE, config.CORNER_TAPER_GAIN * left_to_go))
        error = wanted - got
        self._integral = max(0.0, min(config.TURN_I_MAX, self._integral + config.TURN_KI * error * dt))
        diff = max(0.0, config.CORNER_FF * wanted + config.TURN_KP * error + self._integral)
        outer = config.CORNER_DUTY_PCT + 0.5 * diff
        inner = config.CORNER_DUTY_PCT - 0.5 * diff
        if outer > config.DUTY_MAX_PCT:
            inner -= outer - config.DUTY_MAX_PCT
            outer = config.DUTY_MAX_PCT
        inner = max(-config.CORNER_MAX_REVERSE_PCT, inner)
        floor = config.DUTY_MIN_PCT
        if -floor < inner < floor:
            inner = floor if inner >= floor / 2 else (-floor if inner <= -floor / 2 else 0.0)
        return (outer, inner) if self.direction > 0 else (inner, outer)

    def _next(self, phase):
        self.phase = phase
        self._phase_time = 0.0
        self._phase_start = self._odom
        self._good = 0

    def _finish(self, why):
        self.message = why
        print(f"Corner {self._side()}: {why} after {math.degrees(self.turned):.0f} deg")
        self.phase = None
        self._cooldown_until = self._odom + config.CORNER_COOLDOWN_CM

    def _fail(self, why):
        self.message = why
        self.failed = True
        print(f"Corner {self._side()}: gave up ({why}). The run stops here.")
        self.phase = None
        return 0.0, 0.0
