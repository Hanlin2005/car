"""Turns 'go this fast, stay on the lane' into left/right wheel speeds.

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

The output is NOT a wheel speed. The path planning (steps 1-3) only decides a TURN RATE it wants,
in rad/s. An inner loop then adjusts the two wheels' duty cycles with a PID until the turn rate the
car is really making (BNO085 gyro, with the camera as backup, see turnrate.py) equals the wanted
one. There is no map from duty cycle to a linear speed or to a turn rate anywhere: the base duty is
shared by both wheels, and the PID widens the DIFFERENCE between the two wheels' duty cycles, in
proportion to the turn-rate error, until the measured rate matches.

VISION_CONTROL off drives straight. The page sets that and VISION_GAIN.
"""

import math
import time

import config
import steering
from odometry import LanePose


def _clamp(x, limit):
    return max(-limit, min(limit, x))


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


def _curvature(aim):
    """Circle through the car's origin, tangent to its heading, that reaches
    the aim point: kappa = 2x / (x^2 + z^2). + = the point is to the right."""
    x, z = aim
    dist2 = x * x + z * z
    return 0.0 if dist2 < 1e-2 else 2.0 * x / dist2


class LaneFollower:
    def __init__(self):
        self.reset()

    def reset(self):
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
        # Inner turn-rate loop (see _turn_wheels). Duty percent, + = turn left.
        self._tr_i = 0.0
        self._tr_out = 0.0
        self._tr_prev = None
        self._tr_sign = 0         # which way the last clear turn demand went (+1 left, -1 right)
        self.turn_target = 0.0    # the turn rate the planning asks for, rad/s
        self.turn_meas = None     # the turn rate measured this tick, None = no usable reading
        self.turn_diff = 0.0      # duty difference the PID asks for (right minus left), percent
        self.servo = 0.0          # servo steering: -1 (full right) .. +1 (full left)
        self.turn_p = 0.0

    def hold_turn(self):
        """The wheels are not obeying the steering (starting from rest): build nothing up."""
        self._tr_i = self._tr_out = 0.0
        self._tr_prev = None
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

    def _turn_wheels(self, wanted, measured, base, dt):
        """The inner loop. wanted and measured are turn rates in rad/s (+ = left). Returns the left
        and right duty cycles in percent.

        A PID on (wanted - measured) gives the duty DIFFERENCE D = right - left (+ = turn left). The
        wheels sit either side of the base duty: left = base - D/2, right = base + D/2, so the more
        the car is short of the wanted rate the wider the gap gets. A wheel cannot go below 0 or above
        DUTY_MAX_PCT; what does not fit is moved onto the other wheel so the difference is kept, and a
        wheel asked for less than DUTY_MIN_PCT (the motor would not turn) is sent as 0.
        Without a measurement the last PID output is held."""
        self.turn_target = wanted
        self.turn_meas = measured
        # With servo steering the PID's output is the steering angle, so its limit (and the
        # anti-windup) is full lock rather than the largest duty.
        top = steering.PID_FULL_LOCK if steering.STEERING_SERVO else config.DUTY_MAX_PCT
        # The turn changed direction: what the integral built up for the old direction is wrong now.
        sign = 1 if wanted > config.TURN_SIGN_DEADBAND else -1 if wanted < -config.TURN_SIGN_DEADBAND else 0
        if sign != 0:
            if self._tr_sign != 0 and sign != self._tr_sign:
                self._tr_i = 0.0
            self._tr_sign = sign
        if measured is not None:
            err = wanted - measured
            slope = 0.0
            if self._tr_prev is not None and dt > 0:
                slope = -(measured - self._tr_prev) / dt       # d(error)/dt while the wanted rate is steady
            self._tr_prev = measured
            self.turn_p = config.TURN_KP * err
            out = self.turn_p + self._tr_i + config.TURN_KD * slope
            # anti-windup: no integrating while the output is already at its limit and the error pushes further
            if not (abs(out) >= top and out * err > 0):
                self._tr_i = _clamp(self._tr_i + config.TURN_KI * err * dt, config.TURN_I_MAX)
            self._tr_out = self.turn_p + self._tr_i + config.TURN_KD * slope
        else:
            self._tr_prev = None
        diff = _clamp(self._tr_out, top)
        self.turn_diff = diff
        if steering.STEERING_SERVO:
            self.servo = diff / steering.PID_FULL_LOCK
            duty = max(0.0, min(config.DUTY_MAX_PCT, base))
            return duty, duty
        left = base - 0.5 * diff
        right = base + 0.5 * diff
        # keep both inside 0..top without losing the difference
        if left < 0.0:
            right, left = min(top, right - left), 0.0
        elif right < 0.0:
            left, right = min(top, left - right), 0.0
        if left > top:
            right, left = max(0.0, right - (left - top)), top
        elif right > top:
            left, right = max(0.0, left - (right - top)), top
        floor = config.DUTY_MIN_PCT
        if 0.0 < left < floor:
            left = 0.0
        if 0.0 < right < floor:
            right = 0.0
        return left, right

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
               gain_scale=1.0, merge_blend=0.0, turn_meas=None, base_duty=0.0,
               merge_lane=None, relock_shift=None, forward_speed=0.0, gyro_yaw_rate=None, mapped=None):
        """Return (left, right) wheel DUTY CYCLES in percent.

        speed is the nominal forward speed in cm/s and is used ONLY to turn the path's curvature
        into a wanted turn rate (omega = v * kappa). turn_meas is the turn rate the car is really
        making (turnrate.py), base_duty the duty both wheels share.

        telemetry is car_link.telemetry (encoder distances). relock clears the
        pose so the next good camera frame re-locks the lane path. gain_scale
        multiplies the steering gain for this update (lane changes use
        MERGE_SHARPNESS).
        """
        now = time.monotonic() if now is None else now
        dt = 0.05 if self._last_time is None else min(max(now - self._last_time, 0.001), 0.5)
        self._last_time = now

        if speed == 0.0:
            self.reset()
            self._last_time = now
            return 0.0, 0.0

        if relock:
            if relock_shift is None:
                self.pose.reset()
                self._tr_i = self._tr_out = 0.0
            else:
                # Change coordinate frames without losing the predicted pose or yaw.
                self.pose.x -= relock_shift
            self._rejects = 0
            self._offset = None
            self.trim = 0.0
            self._cam_t = self._cam_rate_t = None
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
            self._tr_i = self._tr_out = 0.0
            self.lane_lost = False
            return base_duty, base_duty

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
        if not map_tracking and (not self.pose.locked or cam_age is None or \
                cam_age > config.ODOM_BLIND_TIMEOUT_S or \
                blind_cm > getattr(config, "ODOM_BLIND_DISTANCE_CM", float("inf"))):
            self.lane_lost = True
            self._omega = self.omega = 0.0
            self._tr_i = self._tr_out = 0.0
            self.aim = None
            return 0.0, 0.0

        # Follow x = target_offset using the fused pose (encoders bridge camera gaps).
        self.lane_lost = not map_tracking and (cam_age is None or cam_age > config.LANE_LOST_TIMEOUT_S)
        # Integral trim: a small error that persists shifts the target the
        # other way until the car actually sits on it. Only inside TRIM_BAND_CM
        # (not while crossing lanes) and only on a fresh camera frame, so
        # odometry-only stretches do not wind it up.
        ki = getattr(config, "TRIM_KI", 0.0)
        if merge_lane is not None:
            self.trim = 0.0
        elif ki > 0 and accepted:
            err = self.pose.x - target_offset
            if abs(err) < getattr(config, "TRIM_BAND_CM", 10):
                lim = getattr(config, "TRIM_MAX_CM", 5)
                self.trim = _clamp(self.trim + ki * err * dt, lim)
        self.target = target_offset - self.trim
        self.aim = _aim_point(self.pose.x, self.pose.theta, self.target)
        self.kappa = _curvature(self.aim)
        target_omega = -config.VISION_GAIN * config.PURSUIT_GAIN_SCALE * gain_scale * speed * self.kappa
        # Bend feed-forward: steer into a curve the tape shows ahead before the car is off line.
        # omega + is left; a tape bending right (direction +1) needs a right turn (2026-12-08).
        ff = getattr(config, "BEND_FEEDFORWARD", 0.0)
        if ff and lane is not None and merge_lane is None and getattr(lane, "bend_direction", 0):
            target_omega += -ff * speed * min(lane.bend_curvature, 1.0 / 25.0) * lane.bend_direction
        # Damping: oppose the heading's rate of change. theta + is nose right;
        # omega + turns left (theta down). A swing to the right (rate > 0)
        # gets a left turn added, which also softens the controller's own turns.
        if self._prev_theta is not None:
            raw_rate = (self.pose.theta - self._prev_theta) / dt
            a = config.HEADING_RATE_FILTER
            self._theta_rate = (1.0 - a) * self._theta_rate + a * raw_rate
            target_omega += config.HEADING_DAMPING * self._theta_rate
        self._prev_theta = self.pose.theta
        # The wanted turn rate: what pure pursuit asks for (a lane change asks for more, within its
        # own cap), eased in at MAX_OMEGA_RATE. The inner loop makes the car actually turn at it.
        gain = 1.0 + merge_blend * (config.CHANGE_GAIN - 1.0)
        cap = config.MAX_OMEGA + merge_blend * (config.CHANGE_MAX_OMEGA - config.MAX_OMEGA)
        target_omega = _clamp(target_omega * gain, cap)
        self._omega += _clamp(target_omega - self._omega, config.MAX_OMEGA_RATE * dt)
        self.omega = self._omega
        return self._turn_wheels(self._omega, turn_meas, base_duty, dt)
