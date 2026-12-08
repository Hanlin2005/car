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

import car_link
import config


@dataclass
class CornerSight:
    distance_cm: float   # from the camera to where the tape starts to bend
    direction: int       # +1 right, -1 left
    offset: float = None   # car right of lane center, from the straight tape before the bend
    heading: float = None  # nose right of the lane, same source
    angle_rad: float = None  # how far the tape turns at the bend (sighted, radians, >= 0)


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
        found.append((direction, onset, float(slope), float(start), float(angle)))

    if not found or len({f[0] for f in found}) != 1:
        return None
    direction = found[0][0]
    heading = -math.atan(sum(f[2] for f in found) / len(found))
    centers = []
    for _d, _onset, slope, start, _angle in found:
        side = 1 if start > 0 else -1      # which side of the car this tape is on
        centers.append((start - side * 0.5 * config.LANE_WIDTH_CM * math.hypot(1.0, slope)) * math.cos(heading))
    offset = -sum(centers) / len(centers)
    # The inside tape has the sharp corner, so its distance is the better one.
    inner = [f for f in found if f[3] * direction > 0]
    onset = min(f[1] for f in (inner or found))
    angles = sorted(f[4] for f in found)
    return CornerSight(onset, direction, offset, heading, angles[len(angles) // 2])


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
        self._z = 0.0            # forward position relative to the intersection of lane centers
        self._exit_angle = 0.0   # signed direction of the outgoing lane in the incoming frame
        self._lane_index = None
        self._wheels = None
        self._last_rate = 0.0
        self._sight_angle = None   # bend angle measured when the corner was sighted (radians)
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
        self._rotation_rate = 0.0
        self._aims = []              # camera estimates of how far to rotate, from consecutive frames
        self._aim_offset = None      # where the camera last put the car in the new lane
        self.camera_target = False   # the rotation now ends where the camera says the new lane is

    def _aim_by_camera(self, lane):
        """Once both lines of the new lane are in view, the camera measures how far is still to
        turn. The target planned at the start rests on a heading read while the lines were already
        bending, which can be tens of degrees out."""
        if (self.turned < math.radians(config.CORNER_AIM_AFTER_DEG) or lane is None
                or not (lane.left_lane_exists and lane.right_lane_exists)):
            self._aims = []
            return
        # Only a pair the detector can vouch for: the lane the car is meant to come out in,
        # placed on the course, seen nearly square-on. 2026-12-07: a pink|pink pair labelled
        # lane 1 at 25 deg off-axis and "position 2.1" (outside the course) re-aimed a corner
        # from lane 0 to 71 deg; the rotation stopped 26 deg short and the car ran into lane 1.
        if (not lane.lane_confirmed
                or (self._lane_index is not None and lane.lane_index != self._lane_index)
                or lane.lane_pos is None or not -0.2 <= lane.lane_pos <= config.LANE_COUNT + 0.2
                or abs(lane.heading) > config.CORNER_AIM_MAX_HEADING):
            self._aims = []
            return
        # lane.heading + = nose right of the lane: past it in a right turn, short of it in a left one.
        aim = self.turned - self.direction * lane.heading
        if not math.radians(config.CORNER_AIM_MIN_DEG) <= aim <= math.radians(config.CORNER_AIM_MAX_DEG):
            self._aims = []          # the old lane still in view, or a bad reading
            return
        self._aims = (self._aims + [aim])[-config.CORNER_AIM_FRAMES:]
        if (len(self._aims) == config.CORNER_AIM_FRAMES
                and max(self._aims) - min(self._aims) <= math.radians(config.CORNER_AIM_SPREAD_DEG)):
            if not self.camera_target:
                print(f"Corner {self._side()}: the camera puts the new lane at "
                      f"{math.degrees(aim):.0f} deg (planned {math.degrees(self.target):.0f})")
            self.target = sorted(self._aims)[len(self._aims) // 2]
            self._aim_offset = lane.offset
            self.camera_target = True

    @property
    def rotating(self):
        return self.phase == TURN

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
            enc = car_link.wheel_cm(telemetry) if car_link.trusted_wheels() else None
            wheels = (float(telemetry.get("left_dist", 0.0)), float(telemetry.get("right_dist", 0.0)))
        except (KeyError, TypeError, ValueError):
            enc = None
            wheels = None
        step = 0.0
        if enc is not None and self._enc is not None and abs(enc - self._enc) < 30:
            step = enc - self._enc
            # Slip guard (2026-12-08): a stalled or spinning wheel inflated the averaged distance (41 vs
            # 66 cm over one approach) and the turn started early. If the two wheels disagree by more
            # than the yaw the gyro saw can explain, believe the smaller step.
            if wheels is not None and self._wheels is not None:
                dl, dr = wheels[0] - self._wheels[0], wheels[1] - self._wheels[1]
                track = getattr(config, "TRACK_CM", 14.0)
                explained = abs(self._last_rate * dt) * track + 2.0
                if abs(dl - dr) > explained and max(abs(dl), abs(dr)) < 30:
                    step = min(dl, dr) if dl >= 0 and dr >= 0 else step
        self._enc = enc
        self._wheels = wheels
        if not moving or abs(step) > 1e-3:
            self._enc_still = 0.0
        else:
            self._enc_still += dt
            if self._enc_still > config.CORNER_ENCODER_TIMEOUT_S:
                step = config.CORNER_ASSUMED_SPEED_CMPS * dt
        self._odom += step
        return step

    def update(self, lane, telemetry, rate, source, dt, base_duty, moving, allowed, steer,
               lane_index=None):
        """One control tick. Returns (left, right) duty while a corner is being
        driven, else None.

        rate / source: turn rate (+ = left) and where it came from. moving: the
        wheels were commanded last tick. allowed: a new corner may start now.
        base_duty: 0 pauses the corner (obstacle, e-stop). steer(wanted_rate,
        rate, base, dt) -> (left, right) is the normal turn-rate loop.
        """
        dt = max(0.0, min(dt, 0.2))
        self._last_rate = float(rate) if (source == "imu" and rate is not None) else 0.0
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
            self._lane_index = lane_index
            self._sight_angle = getattr(sight, "angle_rad", None) if sight is not None else None
            # The sighting is already expressed at the current frame time.
            step = dt = 0.0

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
        mid_heading = self.theta - 0.5 * rate * dt
        forward_step = step * math.cos(mid_heading)
        self.theta -= rate * dt
        self.x += step * math.sin(mid_heading)
        if self.phase == TURN:
            self._z += forward_step
            self.turned -= self.direction * rate * dt

        if self.phase == APPROACH:
            self.to_turn -= forward_step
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
            turn_deg = config.CORNER_ANGLE_DEG
            if getattr(config, "CORNER_ANGLE_FROM_SIGHT", True) and self._sight_angle:
                # Rotate by the angle the tape was seen to turn, not a fixed 90: a 45 deg kink
                # and a 90 deg corner then use the same code (2026-12-08).
                turn_deg = max(config.CORNER_ANGLE_MIN_DEG,
                               min(config.CORNER_ANGLE_MAX_DEG, math.degrees(self._sight_angle)))
            self.turn_deg = turn_deg
            self.target = math.radians(turn_deg) - self.direction * self.theta
            self._exit_angle = self.direction * math.radians(turn_deg)
            self._z = -(self.to_turn + config.CORNER_RADIUS_CM)

        if self.phase == TURN:
            self._aim_by_camera(lane)
            got = -self.direction * rate
            left_to_go = self.target - self.turned
            if (self._phase_time > config.CORNER_NO_ROTATION_S
                    and self.turned < math.radians(config.CORNER_NO_ROTATION_DEG)):
                # Either the car is stuck or the gyro is lying. Pushing on would spin it blind.
                return self._fail("no rotation measured")
            if left_to_go - max(0.0, got) * config.CORNER_COAST_S > 0.0:
                if self._phase_time > config.CORNER_TURN_TIMEOUT_S:
                    return self._fail("turn did not finish")
                return self._rotate(left_to_go, got, dt, min(base_duty, config.CORNER_DUTY_PCT))
            # Finishing the rotation says which way we face. It does not put
            # the axle on the new centerline. Project its displacement onto
            # the outgoing lane's right axis to preserve any shortfall or overrun.
            if self.camera_target:               # the camera measured both directly
                self.x = self._aim_offset
                self.theta = self.direction * (self.turned - self.target)
            else:
                self.x = self.x * math.cos(self._exit_angle) - self._z * math.sin(self._exit_angle)
                self.theta -= self._exit_angle
            self._next(EXIT)

        # EXIT
        if lane is not None and (self._lane_index is None or lane.lane_index == self._lane_index):
            both = lane.left_lane_exists and lane.right_lane_exists
            plausible = abs(lane.heading - self.theta) < config.CORNER_EXIT_HEADING
            if plausible:
                self._correct(lane.offset, lane.heading, 0.4 if both else 0.15)
            # 2026-12-08: with the low webcam one boundary is often all that is in view right after a
            # turn; a plausible single-line fix near the lane centre is enough to hand back.
            one = lane.left_lane_exists or lane.right_lane_exists
            solid = both and lane.lane_confirmed or (one and getattr(config, "CORNER_EXIT_ONE_LINE", True))
            if solid and plausible and abs(lane.offset) < config.CORNER_EXIT_OFFSET_CM:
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
        # A remembered position can be far out after a wide turn. It may lean the car toward the
        # centre, never swing it round.
        across = max(-config.CORNER_EXIT_OFFSET_CM, min(config.CORNER_EXIT_OFFSET_CM, self.x))
        wanted = config.CORNER_HEADING_GAIN * self.theta + config.CORNER_OFFSET_GAIN * across
        wanted = max(-config.MAX_OMEGA, min(config.MAX_OMEGA, wanted))
        return steer(wanted, rate, duty, dt)     # may push one wheel past duty: it stalls otherwise

    def _rotate(self, left_to_go, got, dt, duty):
        """Inside wheel first: it slows and reverses while the outside wheel keeps the corner duty.
        Only what that cannot deliver (the gyro still short of the wanted rate) goes onto the
        outside wheel. The tyres scrub hard in a turn, and a car held to the corner duty on both
        wheels may not rotate at all."""
        cruise = config.CORNER_RATE * duty / max(config.CORNER_DUTY_PCT, 1.0)
        remaining = max(0.0, left_to_go - max(0.0, got) * config.CORNER_COAST_S)
        target = min(cruise, max(config.CORNER_MIN_RATE, config.CORNER_TAPER_GAIN * remaining))
        self._rotation_rate = min(target, self._rotation_rate + config.CORNER_YAW_ACCEL * dt)
        error = self._rotation_rate - got
        reverse = min(duty, config.CORNER_MAX_REVERSE_PCT)
        limit = duty + reverse                            # all the inside wheel can give
        headroom = max(0.0, config.DUTY_MAX_PCT - duty)   # what the outside wheel can add
        feedback = config.CORNER_FF * self._rotation_rate + config.TURN_KP * error
        if error < 0 or feedback + self._integral < limit + headroom:
            self._integral = max(0.0, min(config.TURN_I_MAX, self._integral + config.TURN_KI * error * dt))
        asked = max(0.0, feedback + self._integral)
        inner = duty - min(limit, asked)
        outer = duty + min(headroom, max(0.0, asked - limit))
        # The drive loop raises a small duty on a wheel to that wheel's floor (the right wheel's is
        # 55 %): an inside wheel asked for 5 % then creeps forward at 55 % and the "pivot" becomes a
        # wide arc that lands the car a lane toward the inside (2026-12-07, right turns from lane 0).
        # Below the floor the inside wheel stops instead.
        inner_floor = max(config.DUTY_MIN_PCT,
                          config.RIGHT_DUTY_FLOOR_PCT if self.direction > 0 else config.LEFT_DUTY_FLOOR_PCT)
        if 0.0 < inner < inner_floor:
            inner = 0.0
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
