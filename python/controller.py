"""Turns 'go this fast, stay on the lane' into a speed and a curvature.

LaneFollower tracks a straight lane-center path in 2D:

  1. Wheel encoders update a lane-frame pose (x = right of center, theta =
     heading). See odometry.py.
  2. A good camera reading nudges that pose toward the measured offset and
     heading (not a full rewrite every frame).
  3. Pure pursuit aims PURE_PURSUIT_LOOKAHEAD_CM ahead on the path x = target
     (usually the lane center). Steering uses the fused pose, so between
     camera frames the car still follows the line instead of twitching on
     every noisy image.
  4. If the camera is gone longer than LANE_LOST_TIMEOUT_S, stop. Brief gaps
     keep following on odometry alone.

The output is a drive duty and a curvature (kappa = 1 / turn radius in 1/cm, + = left), left in
self.kappa_cmd and never tighter than the car can turn. ackermann.py makes it a steering angle, with
an optional small gyro correction.

VISION_CONTROL off drives straight. The page sets that and VISION_GAIN.
"""

import math
import time

import numpy as np

import ackermann
import bend_path
import config
import steering
from odometry import LanePose


def _clamp(x, limit):
    return max(-limit, min(limit, x))


# For the page: the point pure pursuit is steering at, vehicle frame (cm right, cm ahead), or None.
latest = {"aim": None}


def _aim_point(offset, heading, target_offset):
    """The point pure pursuit steers at, in the vehicle frame (x right, z
    ahead of the camera, real cm): the path point one lookahead
    ahead. Path point (target is already removed via err) at (0, ld) in the
    path frame, relative to the car at (err, 0)."""
    err = offset - target_offset
    dead = getattr(config, "PURE_PURSUIT_DEADZONE_CM", 0.0)
    if abs(err) < dead:
        err = 0.0
    ld = config.PURE_PURSUIT_LOOKAHEAD_CM
    cos_h = math.cos(heading)
    sin_h = math.sin(heading)
    return (-err * cos_h - ld * sin_h,
            -err * sin_h + ld * cos_h)


def middle_usable(middle, now):
    """Whether the middle of the white lines (vision.latest_middle) can be steered at."""
    if not config.FOLLOW_WHITE_LINES or middle is None or now is None or middle["look"] is None:
        return False
    x, z = middle["look"]
    return (middle["quality"] in (("two lines", "one line") if config.WHITE_LINE_MIN_LINES < 2 else ("two lines",))
            and now - middle["time"] <= config.WHITE_LINE_MAX_AGE_S
            and z >= 10.0 and abs(x) <= config.WHITE_LINE_MAX_SIDE_CM)


def _curvature(aim):
    """Circle through the car's origin, tangent to its heading, that reaches
    the aim point: kappa = 2x / (x^2 + z^2). + = the point is to the right."""
    x, z = aim
    dist2 = x * x + z * z
    return 0.0 if dist2 < 1e-2 else 2.0 * x / dist2


def _stanley(path, s, offset, heading, speed, pending=0.0, gain=None):
    """Curvature (1/cm, + = left) that keeps the front of the car on a lane-change path.

    offset (cm, + = right) and heading (rad, + = nose right) are the car's, at the camera, which sits
    about over the front axle. The wheels point along the path, plus a pull back toward it. At the
    front axle the path's direction already accounts for its bend, so there is no separate bend term.

    The car answers STEER_DELAY_S late, so it is first moved on by that long: pending is the average
    curvature (+ = left) already commanded in that time and still to take effect."""
    delay = config.STEER_DELAY_S
    later = heading - speed * pending * delay
    offset += speed * math.sin((heading + later) / 2) * delay
    heading, s = later, s + speed * delay
    error = offset - path.offset_at(s)
    angle = (path.heading_at(s) - heading
             - math.atan((config.STANLEY_GAIN if gain is None else gain) * error / (speed + config.STANLEY_SOFT_CMPS)))
    limit = math.radians(60)                    # steer() clamps to the real lock; this keeps tan() sane
    return -math.tan(max(-limit, min(limit, angle))) / steering.WHEELBASE_CM


def _merge_aim(offset, heading, target):
    """2026-12-10 (user): the point a lane change steers at with MERGE_PURSUIT: on the new lane's middle
    (x = target), MERGE_PURSUIT_LOOKAHEAD_CM ahead of the camera. Returned in the rear axle's frame
    (x right, z ahead of the rear axle, cm): the circle of the commanded curvature starts there."""
    back = config.CAMERA_TO_REAR_AXLE_CM
    err = offset - back * math.sin(heading) - target
    ld = config.MERGE_PURSUIT_LOOKAHEAD_CM + back
    cos_h, sin_h = math.cos(heading), math.sin(heading)
    return (-err * cos_h - ld * sin_h,
            -err * sin_h + ld * cos_h)


def _merge_pursuit(target, offset, heading, speed, pending=0.0):
    """Curvature (1/cm, + = left) for a lane change by pure pursuit (MERGE_PURSUIT), from the remembered
    position: no camera needed. Moved on by STEER_DELAY_S first, as in _stanley. Returns (kappa, aim)."""
    delay = config.STEER_DELAY_S
    later = heading - speed * pending * delay
    offset += speed * math.sin((heading + later) / 2) * delay
    aim = _merge_aim(offset, later, target)
    return -_curvature(aim), aim


class LaneFollower:
    def __init__(self):
        self.reset()

    def reset(self):
        self._sent = []           # (time, curvature) of recent steering commands
        self.pose = LanePose()
        self._omega = 0.0
        self._last_seen = None
        self._last_time = None
        self._rejects = 0
        self.rejected = 0
        self.lane_lost = False
        self.omega = 0.0
        # What pure pursuit is steering at, for the page: the target offset
        # (after trim), the aim point (x, z) and the curvature to reach it.
        self.target = 0.0
        self.aim = None
        self.middle_used = False
        self.bend_used = False     # steering along the lane middle laid down for a bend (bend_path.py)
        self.bend_direction = 0    # +1 right-hand bend, -1 left, while bend_used
        self.bend_points = None    # that middle in the camera's frame now, for the page
        self.kappa = 0.0
        # Last accepted camera offset, for rejecting one-frame jumps.
        self._offset = None
        self._seen_odom = None     # odometer reading at the last accepted camera frame
        self.trim = 0.0            # integral trim applied to the target offset (see TRIM_KI)
        self._last_target = None
        # Filtered rate of change of the fused heading, for damping.
        self._prev_theta = None
        self._theta_rate = 0.0
        # Turn rate seen by the camera (rad/s, + = turning left), from the lane heading of
        # consecutive frames that both saw both lines. See _camera_turn_rate.
        self._cam_theta = None
        self._cam_t = None
        self._cam_rate = 0.0
        self._cam_rate_t = None
        self.turn_target = 0.0    # the yaw rate that curvature makes at the nominal speed, rad/s
        self.kappa_cmd = 0.0      # the commanded curvature, 1/cm, + = left

    def hold_turn(self):
        """The wheels are not obeying the steering (starting from rest): build nothing up."""
        self._omega = self.omega = 0.0
        self.trim = 0.0

    def _camera_turn_rate(self, heading, usable, now):
        """Update the camera's turn rate. usable: this frame's heading is a real heading
        (both lines seen, not sitting on a line). The rate is the change in heading
        between two consecutive usable frames; one unusable frame breaks the chain."""
        if not usable:
            self._cam_t = None
            return
        theta = heading
        if self._cam_t is not None:
            gap = now - self._cam_t
            step = theta - self._cam_theta
            if 0.005 < gap <= config.CAM_RATE_MAX_GAP_S and abs(step) <= config.CAM_RATE_MAX_STEP:
                raw = -step / gap              # theta + = nose right, so turning left = theta falling
                a = config.CAM_RATE_FILTER
                self._cam_rate = (1.0 - a) * self._cam_rate + a * raw
                self._cam_rate_t = now
        self._cam_theta, self._cam_t = theta, now

    def camera_turn_rate(self, now):
        """The camera's turn rate (+ = left) if the last usable pair of frames is recent, else None."""
        if self._cam_rate_t is None or now - self._cam_rate_t > config.CAM_RATE_MAX_GAP_S:
            return None
        return self._cam_rate

    def steer(self, kappa, base):
        """Command a curvature (1/cm, + = left) at a drive duty. Returns the (left, right) duty, which
        are equal: the front wheels do the turning and the Arduino splits the rear wheels."""
        self.kappa_cmd = ackermann.clamp_kappa(kappa)
        self.turn_target = self.kappa_cmd * config.NOMINAL_SPEED_CMPS
        duty = max(0.0, min(config.DUTY_MAX_PCT, base))
        return duty, duty

    def _pending_curvature(self, now):
        """Average curvature commanded over the last STEER_DELAY_S: what the car has yet to do."""
        total, end = 0.0, now
        for sent, kappa in reversed(self._sent):
            start = max(sent, now - config.STEER_DELAY_S)
            if start >= end:
                break
            total += kappa * (end - start)
            end = start
        return total / config.STEER_DELAY_S if config.STEER_DELAY_S > 0 else 0.0

    def _bend_aim(self, bend, odometer, speed, now):
        """Pure pursuit along the lane middle laid down for a bend (vision.latest_bend()): (point steered
        at, camera frame now; curvature 1/cm, + = right; the middle in the camera frame now), or None.

        The vision thread placed the middle for its frame's (wheel cm, gyro yaw). It is carried on by how
        far the car has gone and turned since, then once more by what the car will do before a command
        sent now takes effect (STEER_DELAY_S at the measured speed, along the curvature already sent)."""
        if not config.BEND_PATH or bend is None or not bend.get("active") or now - bend["time"] > config.BEND_PATH_MAX_AGE_S:
            return None
        then = bend.get("odometer") or (None, None)
        if odometer is None or None in odometer or None in then:
            return None
        travelled = odometer[0] - then[0]
        turned = math.remainder(odometer[1] - then[1], math.tau)
        if abs(travelled) > 100.0:
            return None
        camera_offset = (0.0, config.CAMERA_TO_REAR_AXLE_CM)
        # Encoders and gyro describe motion about the rear axle, so transform the path there first.
        rear_points = np.asarray(bend["points"], dtype=float) + camera_offset
        points = bend_path.moved(rear_points, travelled, turned)
        ahead = max(0.0, speed) * config.STEER_DELAY_S
        turn = -self._pending_curvature(now) * ahead
        later = bend_path.moved(points, ahead, turn)
        out = bend_path.pursue(later, config.BEND_PATH_LOOKAHEAD_CM, 0.0)
        if out is None:
            return None
        # the point steered at, back in the camera's frame now (for the aim dot)
        (x, z), kappa = out
        aim = bend_path.to_world(np.array([[x, z]]),
                                 (ahead * math.sin(turn / 2), ahead * math.cos(turn / 2), turn))[0] - camera_offset
        return (float(aim[0]), float(aim[1])), kappa, points - camera_offset

    def _match_merge_tape(self, lane, merge_lane):
        """Associate one visible tape with the predicted boundaries of this lane."""
        half = config.LANE_WIDTH_CM / 2
        best = None
        best_error = config.LANE_JUMP_CM
        for boundary, slot in ((-half, merge_lane), (half, merge_lane + 1)):
            color = config.LANE_TAPE_COLORS[slot]
            for seen_color, distance, angle in lane.tape_observations:
                if seen_color != color or abs(-angle - self.pose.theta) > config.MERGE_POSE_HEADING_GATE:
                    continue
                offset = boundary - distance
                error = abs(offset - self.pose.x)
                if error < best_error:
                    best_error = error
                    best = offset
        return best

    def update(self, lane, speed, target_offset, telemetry=None, now=None, relock=False,
               gain_scale=1.0, merge_blend=0.0, base_duty=0.0,
               merge_lane=None, relock_shift=None, forward_speed=0.0, gyro_yaw_rate=None, mapped=None, path=None,
               middle=None, bend=None, odometer=None):
        """Return (left, right) wheel DUTY CYCLES in percent, and set self.kappa_cmd.

        speed is the nominal forward speed in cm/s, which the tuning's turn-rate limits are written
        against. base_duty is the drive duty.

        telemetry is car_link.telemetry (encoder distances). relock clears the
        pose so the next good camera frame re-locks the lane path. gain_scale
        multiplies the steering gain for this update (lane changes use
        MERGE_SHARPNESS).

        path is (LanePath, distance along the road) during a lane change, from Planner.follow_path().

        bend is vision.latest_bend() while plainly following a lane, and odometer the (wheel cm, gyro
        yaw) now: in a bend the car follows the lane middle laid down on the map (bend_path.py) instead.
        """
        now = time.monotonic() if now is None else now
        dt = 0.05 if self._last_time is None else min(max(now - self._last_time, 0.001), 0.5)
        previous, self._last_time = self._last_time, now
        if previous is not None:
            self._sent = [c for c in self._sent if now - c[0] < 1.0] + [(previous, self.kappa_cmd)]

        if speed == 0.0:
            self.reset()
            self._last_time = now
            return 0.0, 0.0

        if relock:
            if relock_shift is None:
                self.pose.reset()
            else:
                # Change coordinate frames without losing the predicted pose or yaw.
                self.pose.x -= relock_shift
            self._rejects = 0
            self._offset = None
            self.trim = 0.0
            self._cam_t = self._cam_rate_t = None
        # 2026-12-10: in a bend, follow the laid-down lane middle, whatever the camera does this frame.
        bend_aim = None
        if merge_lane is None and not target_offset:
            bend_aim = self._bend_aim(bend, odometer, forward_speed, now)
        if self.bend_used and bend_aim is None:
            # Out of the bend. The lane pose was left to the straight-lane camera fits, which jump about
            # in a bend: start it over from the next camera frame (this one, if it has the lane).
            self.pose.reset()
            self._offset = None
            self._rejects = 0
            self.trim = 0.0
            self._prev_theta = None
            self._cam_t = self._cam_rate_t = None
        self.bend_used = bend_aim is not None
        self.bend_direction = int(bend.get("direction", 0)) if self.bend_used else 0
        self.bend_points = bend_aim[2] if self.bend_used else None
        # A new lane-change target: start the trim over.
        if self._last_target is not None and abs(target_offset - self._last_target) > config.LANE_WIDTH_CM / 6:      # cm (a sixth of a lane)
            self.trim = 0.0
        self._last_target = target_offset

        if telemetry is not None and config.POSE_FROM_ENCODERS:
            if self.pose.locked:
                self.pose.predict(telemetry)
            else:
                # Seed encoder baselines so the first lock does not get a huge Δ.
                self.pose.capture_baseline(telemetry)
        elif self.pose.locked:
            # A brief loss of tape can happen in ordinary following as well as
            # during a merge. Keep the last observed lane in the moving car's frame.
            self.pose.advance(forward_speed * dt, -(gyro_yaw_rate or 0.0) * dt)

        if not config.VISION_CONTROL:
            self._omega = self.omega = 0.0
            self.lane_lost = False
            return self.steer(0.0, base_duty)

        usable = False          # this frame's heading is a real heading (see _camera_turn_rate)
        accepted = False
        heading = 0.0
        map_tracking = mapped is not None and merge_lane is not None
        if map_tracking:
            # Re-express the continuous estimate in the lane the planner currently tracks.
            offset = mapped.x - (merge_lane + 0.5) * config.LANE_WIDTH_TRUE_CM
            heading = mapped.heading
            self.pose.lock(offset, heading)
            accepted = usable = mapped.corrected
            self._offset = offset
        elif lane is not None:
            heading = _clamp(lane.heading, config.LANE_MAX_HEADING)
            offset = lane.offset
            both = lane.left_lane_exists and lane.right_lane_exists
            accept = True
            partial_merge_fix = False
            if merge_lane is not None:
                geometry = lane.lane_map.get(merge_lane)
                if geometry is not None and geometry.observed:
                    offset = -geometry.center_cm
                    heading = _clamp(-geometry.angle, config.LANE_MAX_HEADING)
                    both = True
                else:
                    accept = both and lane.lane_confirmed and lane.lane_index == merge_lane
                if self.pose.locked:
                    accept = (accept and abs(offset - self.pose.x) <= config.LANE_JUMP_CM
                              and abs(heading - self.pose.theta) <= config.MERGE_POSE_HEADING_GATE)
                    if not accept:
                        match = self._match_merge_tape(lane, merge_lane)
                        if match is not None:
                            offset = match
                            both = False
                            partial_merge_fix = accept = True
                if not accept:
                    self.rejected += 1
            elif self._offset is not None and \
                    abs(lane.offset - self._offset) > config.LANE_JUMP_CM:
                self._rejects += 1
                if self._rejects < config.LANE_JUMP_CONFIRM:
                    accept = False
                    self.rejected += 1
                else:
                    self._offset = None
            if accept:
                accepted = True
                self._rejects = 0
                self._offset = offset
                blend = config.ODOM_CAMERA_BLEND if both else 0.5 * config.ODOM_CAMERA_BLEND
                # One line only, and the car is sitting on it (mid lane change):
                # the line runs under the camera and its slope is not a heading.
                # Take the offset, keep the odometry heading.
                on_line = (not both and abs(abs(lane.offset) - config.LANE_WIDTH_CM / 2)
                           < getattr(config, "SINGLE_LINE_HEADING_BAND_CM", 0.0))
                heading_blend = 0.0 if on_line or partial_merge_fix else None
                usable = both and not on_line
                if not self.pose.locked:
                    self.pose.lock(offset, 0.0 if on_line else heading)
                else:
                    self.pose.correct(offset, heading, blend, heading_blend=heading_blend)
        if accepted:
            self._last_seen = now
            self.lane_lost = False
            if telemetry is not None:
                self._seen_odom = 0.5 * (float(telemetry.get("left_dist", 0.0))
                                         + float(telemetry.get("right_dist", 0.0)))

        self._camera_turn_rate(heading, usable, now)
        cam_age = None if self._last_seen is None else now - self._last_seen
        # Blind distance: how far the wheels have rolled since the camera last
        # saw the lane. Stops the car the same distance past the end of the
        # tape whatever the speed.
        blind_cm = 0.0
        if telemetry is not None and self._seen_odom is not None:
            blind_cm = abs(0.5 * (float(telemetry.get("left_dist", 0.0))
                                 + float(telemetry.get("right_dist", 0.0))) - self._seen_odom)
        if not map_tracking and not self.bend_used and (not self.pose.locked or cam_age is None or \
                cam_age > config.ODOM_BLIND_TIMEOUT_S or \
                blind_cm > getattr(config, "ODOM_BLIND_DISTANCE_CM", float("inf"))):
            self.lane_lost = True
            self._omega = self.omega = 0.0
            self.aim = None
            self.middle_used = False
            latest["aim"] = None
            return self.steer(0.0, 0.0)

        # Follow x = target_offset using the fused pose (encoders bridge camera gaps).
        self.lane_lost = not map_tracking and not self.bend_used and (cam_age is None or cam_age > config.LANE_LOST_TIMEOUT_S)
        # Integral trim: a small error that persists shifts the target the
        # other way until the car actually sits on it. Only inside TRIM_BAND_CM
        # (not while crossing lanes) and only on a fresh camera frame, so
        # odometry-only stretches do not wind it up.
        ki = getattr(config, "TRIM_KI", 0.0)
        if merge_lane is not None:
            self.trim = 0.0
        elif ki > 0 and accepted and not self.bend_used:
            err = self.pose.x - target_offset
            if abs(err) < getattr(config, "TRIM_BAND_CM", 10):
                lim = getattr(config, "TRIM_MAX_CM", 5)
                self.trim = _clamp(self.trim + ki * err * dt, lim)
        self.target = target_offset - self.trim
        # 2026-12-09: aim at the tape's real position at the lookahead, not at the chord the straight
        # fit draws through a bend (BEND_AIM 1 = fully on the curve, 0 = old behaviour).
        # 2026-12-09: with no camera this frame, keep the last seen bend for BEND_BLIND_HOLD_CM of
        # travel (a bend fills the view and the fits drop out right where the steering matters).
        bend = lane
        if lane is not None:
            self._held_bend = lane
        elif getattr(self, '_held_bend', None) is not None and blind_cm <= getattr(config, 'BEND_BLIND_HOLD_CM', 0.0):
            bend = self._held_bend
        aim_gain = getattr(config, 'BEND_AIM', 0.0)
        if aim_gain and bend is not None and merge_lane is None:
            self.target += aim_gain * float(getattr(bend, 'bend_offset_cm', 0.0) or 0.0)
        self.aim = _aim_point(self.pose.x, self.pose.theta, self.target)
        # 2026-12-10: steer along the middle of the white (tape-map) lines when that curve is usable.
        # Otherwise everything stays as before.
        self.middle_used = False
        if merge_lane is None and not target_offset and middle_usable(middle, now):
            self.aim = (float(middle["look"][0]), float(middle["look"][1]))
            self.middle_used = True
            bend = None             # the curve is in the aim point already; no extra bend steering
        if bend_aim is not None:
            # Along the laid-down middle: its own curvature, no gain, no extra bend terms. The front wheels'
            # limit is applied in steer(); MAX_OMEGA (the straight-lane cap) is not.
            self.aim, self.kappa = bend_aim[0], bend_aim[1]
            self.middle_used = False
            latest["aim"] = self.aim
            target_omega = -speed * self.kappa
            self._omega += _clamp(target_omega - self._omega, config.MAX_OMEGA_RATE * dt)
            self.omega = self._omega
            self._prev_theta = None
            return self.steer(self._omega / max(abs(speed), 1.0), base_duty)
        latest["aim"] = self.aim
        self.kappa = _curvature(self.aim)
        if (config.LANE_CHANGE_STANLEY and map_tracking and path is not None
                and getattr(config, "MERGE_PURSUIT", 0) and not getattr(path[0], "settling", False)):
            # 2026-12-10 (user): merge by aiming pure pursuit at a close point in the new lane's middle.
            kappa, aim = _merge_pursuit(path[0].x1, self.pose.x, self.pose.theta, max(0.0, forward_speed),
                                        self._pending_curvature(now))
            kappa = ackermann.clamp_kappa(kappa)
            self.aim = (aim[0], aim[1] - config.CAMERA_TO_REAR_AXLE_CM)      # shown from the camera on the page
            latest["aim"] = self.aim
            self._omega = self.omega = _clamp(kappa * speed, config.MAX_OMEGA)
            self._prev_theta, self._theta_rate = self.pose.theta, 0.0
            return self.steer(kappa, base_duty)
        if config.LANE_CHANGE_STANLEY and map_tracking and path is not None:
            kappa = ackermann.clamp_kappa(
                _stanley(path[0], path[1], self.pose.x, self.pose.theta, max(0.0, forward_speed),
                         self._pending_curvature(now),
                         # 2026-12-10: arriving in the new lane, pull in harder (MERGE_SETTLE_STANLEY_GAIN)
                         gain=(getattr(config, "MERGE_SETTLE_STANLEY_GAIN", None)
                               if getattr(path[0], "settling", False) else None)))
            # Kept up to date so lane following takes over from the same turn rate.
            self._omega = self.omega = _clamp(kappa * speed, config.MAX_OMEGA)
            self._prev_theta, self._theta_rate = self.pose.theta, 0.0
            return self.steer(kappa, base_duty)
        # PURSUIT_GAIN_SCALE tunes straight-lane corrections. On a real curve the point's own curvature is wanted.
        scale = config.WHITE_LINE_GAIN if self.middle_used else config.PURSUIT_GAIN_SCALE
        target_omega = -config.VISION_GAIN * scale * gain_scale * speed * self.kappa
        # Bend feed-forward: steer into a curve the tape shows ahead before the car is off line.
        # omega + is left; a tape bending right (direction +1) needs a right turn (2026-12-08).
        ff = getattr(config, "BEND_FEEDFORWARD", 0.0)
        if ff and bend is not None and merge_lane is None and getattr(bend, "bend_direction", 0):
            target_omega += -ff * speed * min(bend.bend_curvature, 1.0 / 25.0) * bend.bend_direction
        # Damping: oppose the heading's rate of change. theta + is nose right;
        # omega + turns left (theta down). A swing to the right (rate > 0)
        # gets a left turn added, which also softens the controller's own turns.
        if self._prev_theta is not None:
            raw_rate = (self.pose.theta - self._prev_theta) / dt
            a = config.HEADING_RATE_FILTER
            self._theta_rate = (1.0 - a) * self._theta_rate + a * raw_rate
            target_omega += config.HEADING_DAMPING * self._theta_rate
        self._prev_theta = self.pose.theta
        # What pure pursuit asks for (a lane change asks for more, within its own cap), eased in at
        # MAX_OMEGA_RATE. Those limits are written as yaw rates at the nominal speed; the command is
        # the curvature, omega / speed, clamped in steer() to what the front wheels can do.
        gain = 1.0 + merge_blend * (config.CHANGE_GAIN - 1.0)
        cap = config.MAX_OMEGA + merge_blend * (config.CHANGE_MAX_OMEGA - config.MAX_OMEGA)
        target_omega = _clamp(target_omega * gain, cap)
        self._omega += _clamp(target_omega - self._omega, config.MAX_OMEGA_RATE * dt)
        self.omega = self._omega
        return self.steer(self._omega / max(abs(speed), 1.0), base_duty)
