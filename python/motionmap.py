"""Run-local motion estimates. Map axes are right and forward, in centimeters."""
import math
import threading
import time

import config


def _rotate(q, v):
    """Rotate from BNO085 sensor coordinates into its game-rotation frame."""
    w, x, y, z = q
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def world_point(x, z, pose):
    px, pz, h = pose
    s, c = math.sin(h), math.cos(h)
    return (px+c*x+s*z, pz-s*x+c*z)


def solid(lane):
    # 2026-12-06: "both boundaries of the labelled lane" was too strict mid-merge. Leaving lane 1
    # to the left, the far yellow drops out of view at once and the visible pair is red|yellow;
    # the detector fits both, confirms the position (lane_pos 1.1 -> 0.9) but keeps the label
    # lane 1 with its right line unseen for the whole crossing, so every frame was rejected and
    # the map pose coasted blind for 4 s (replay of drive-20261206-192246: the car straightened
    # out 3 cm short of the yellow and sat there). Two robust fits with a confirmed position are
    # as solid as a boundary pair.
    return (lane is not None and lane.lane_confirmed and lane.lane_pos is not None
            and ((lane.left_lane_exists and lane.right_lane_exists)
                 or len(lane.tape_observations) >= 2))


class InertialMap:
    """The diagnostic pose has exactly one motion input: timestamped IMU reports."""
    def __init__(self):
        self.lock = threading.Lock()
        self.yaw_sample = None
        self.reset()

    def reset(self):
        with self.lock:
            self.pose = (0., 0., 0.)
            self.vx = self.vz = 0.
            self.previous = self.axes = self.last_ms = None
            self.bias = [0., 0.]
            self.samples = 0
            self.interrupted = False
            self.anchor = self.candidate = None
            self.anchor_frames = 0
            self.objects = []
            self.pending = []
            self.trail = [(0., 0.)]

    def sample(self, ms, qw, qx, qy, qz, ax, ay, az):
        norm = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
        if not 0.8 < norm < 1.2:
            return
        q = tuple(v/norm for v in (qw,qx,qy,qz))
        fx, fy, _ = _rotate(q, config.IMU_FORWARD_AXIS)
        size = math.hypot(fx,fy)
        if size < .5:
            return
        fx, fy = fx/size, fy/size
        a, b, _ = _rotate(q, (ax,ay,az))
        with self.lock:
            self.yaw_sample = (time.monotonic(), math.atan2(fx, fy))
            dt = 0 if self.last_ms is None else ((ms-self.last_ms) % (2**32)) / 1000
            self.last_ms = ms
            if self.samples < 25:
                if dt > config.IMU_MAX_AGE_S or math.hypot(a,b) > .4:
                    self.samples = 0
                    self.bias = [0.,0.]
                    return
                self.samples += 1
                for i, value in enumerate((a,b)):
                    self.bias[i] += (value-self.bias[i]) / self.samples
                self.axes = fx, fy
                return
            if dt > config.IMU_MAX_AGE_S:
                self.interrupted = True
            if self.interrupted or dt <= 0:
                return
            ex, ey = self.axes
            h = math.atan2(ey*fx-ex*fy, ex*fx+ey*fy)
            a, b = (a-self.bias[0])*100, (b-self.bias[1])*100
            accel = (ey*a-ex*b, ex*a+ey*b)
            old = self.previous or accel
            self.previous = accel
            vx = self.vx + (old[0]+accel[0])*dt/2
            vz = self.vz + (old[1]+accel[1])*dt/2
            x, z, _ = self.pose
            self.pose = (x+(self.vx+vx)*dt/2, z+(self.vz+vz)*dt/2, h)
            self.vx, self.vz = vx, vz
            if math.dist(self.trail[-1], self.pose[:2]) >= 2:
                self.trail.append(self.pose[:2])
                if len(self.trail) > 1500:
                    self.trail = self.trail[::2]

    def yaw(self, now):
        with self.lock:
            if self.yaw_sample and now-self.yaw_sample[0] <= config.IMU_MAX_AGE_S:
                return self.yaw_sample[1]

    def observe(self, lane, objects, now):
        with self.lock:
            if (self.samples < 25 or self.interrupted or self.yaw_sample is None
                    or now-self.yaw_sample[0] > config.IMU_MAX_AGE_S):
                return
            # Place the camera relative to the reference point at the drive axle.
            camera = (*world_point(0, config.CORNER_CAMERA_TO_AXLE_CM, self.pose), self.pose[2])
            if self.anchor is None:
                if solid(lane):
                    fix = (lane.lane_pos*config.LANE_WIDTH_TRUE_CM, lane.heading)
                    stable = (self.candidate and abs(fix[0]-self.candidate[0]) < config.LANE_JUMP_CM
                              and abs(fix[1]-self.candidate[1]) < config.MERGE_POSE_HEADING_GATE)
                    self.anchor_frames = self.anchor_frames+1 if stable else 1
                    self.candidate = fix
                    if self.anchor_frames >= 3:
                        self.anchor = (camera, *fix)
                else:
                    self.anchor_frames = 0
            candidates = []
            for obj in objects:
                if obj.clipped or obj.forward_cm is None or obj.lateral_cm is None:
                    continue
                point = world_point(obj.lateral_cm,obj.forward_cm,camera)
                if any(math.dist(point,p) < config.LANE_WIDTH_TRUE_CM/2 for p in self.objects):
                    continue
                if any(math.dist(point,p) < config.LANE_JUMP_CM for p in self.pending):
                    self.objects.append(point)
                candidates.append(point)
            self.pending = candidates

    def scene(self):
        with self.lock:
            status = "Hold still · zeroing IMU" if self.samples < 25 else "IMU only"
            if self.yaw_sample is None or time.monotonic()-self.yaw_sample[0] > config.IMU_MAX_AGE_S:
                status = "Waiting for IMU"
            if self.interrupted:
                status = "IMU gap · reset on next Run"
            return dict(pose=self.pose, anchor=self.anchor, objects=list(self.objects),
                        trail=list(self.trail), label=status, width=config.LANE_WIDTH_TRUE_CM,
                        count=config.LANE_COUNT, axle=config.CORNER_CAMERA_TO_AXLE_CM,
                        wheels=[config.WHEEL_BASE_CM,config.CAR_WHEEL_WIDTH_CM,config.CAR_WHEEL_DIAMETER_CM],
                        body=[config.CAR_WIDTH_CM, config.CAR_LENGTH_CM])


class LaneMapPose:
    """Camera pose across the lane map, predicted by IMU rotation and axle travel."""
    def __init__(self):
        self.x = self.z = self.heading = 0.
        self.previous = self.candidate = None
        self.locked = False
        self.fix_frames = 0
        self.corrected = False

    def update(self, lane, yaw, wheel, fresh, merging, camera=None):
        """camera limits what the camera may do during a lane change: "off" (crossing) ignores it,
        "check" (arriving) takes only readings that agree with the prediction. None = normal."""
        self.corrected = False
        if yaw is None or not fresh:
            self.__init__()
            return None
        if self.previous:
            old_yaw, old_wheel = self.previous
            dh = math.remainder(yaw-old_yaw, 2*math.pi)
            ds = wheel-old_wheel
            if abs(ds) > config.CAR_LENGTH_CM or abs(dh) > .7:
                self.__init__()
            else:
                old = self.heading
                self.heading += dh
                # In a lane change the camera cannot cover for a missing lever arm: it sits this far
                # ahead of the wheels that are counted, so turning swings it sideways.
                arm = config.CORNER_CAMERA_TO_AXLE_CM if camera is None else config.CAMERA_TO_REAR_AXLE_CM
                self.x += ds*math.sin(old+dh/2) + arm*(math.sin(self.heading)-math.sin(old))
                self.z += ds*math.cos(old+dh/2) + arm*(math.cos(self.heading)-math.cos(old))
        self.previous = yaw,wheel
        if camera is not None and self.locked:
            # 2026-12-08 18:24: crossing, the camera saw one line, placed the car on the wrong side of
            # where it was by over a lane, and it steered off the course. Gyro and wheels are good for
            # the second or two a change takes.
            if camera == "check":
                self._check(lane, full_when_both=bool(getattr(config, "MERGE_SETTLE_CAMERA_FULL", 0)))
            elif camera == "check2":
                # 2026-12-10: second half of the crossing. Gyro and wheels over-counted the sideways
                # travel (12-16 cm real vs 19 believed in every left change on the mat), so the curve
                # "ended" early. Two-line readings that agree within half a lane may correct it now.
                # 2026-12-10 23:50: with the lane horizon fixed, a one-line floor position is within ~1-3 cm of
                # the two-line one (replays), and late in a crossing the camera sees one line 4 times as often
                # as two. MERGE_LATE_SHIFT_ONE_LINE lets those correct x too (gate MERGE_LATE_ONE_LINE_GATE_CM,
                # well under the ~19 cm of a line taken for the wrong boundary); heading stays the gyro's.
                one = bool(getattr(config, "MERGE_LATE_SHIFT_ONE_LINE", 0))
                self._check(lane, two_lines_only=not one,
                            one_line_limit=getattr(config, "MERGE_LATE_ONE_LINE_GATE_CM", None) if one else None)
            else:
                self.fix_frames, self.candidate = 0, None
            return self
        if solid(lane):
            x = lane.lane_pos * config.LANE_WIDTH_TRUE_CM
            h = lane.heading
            steady = (self.candidate and abs(x-self.candidate[0]) <= config.LANE_JUMP_CM
                      and abs(h-self.candidate[1]) <= config.MERGE_POSE_HEADING_GATE)
            self.fix_frames = self.fix_frames+1 if steady else 1
            self.candidate = x,h
            heading_agrees = abs(math.remainder(h-self.heading,2*math.pi)) <= config.MERGE_POSE_HEADING_GATE
            plausible = abs(x-self.x) <= config.LANE_JUMP_CM and heading_agrees
            # Mid-merge a fix that disagrees with the prediction is normally dropped, but one that
            # has been steady for POSE_CAMERA_OVERRIDE_FRAMES frames wins: the prediction runs on one
            # encoder and the inside wheel slips in a turn (2026-12-05: the pose "arrived" in the new
            # lane while the camera saw the car on the boundary, and the change was declared done).
            steady_enough = self.fix_frames >= config.POSE_CAMERA_OVERRIDE_FRAMES
            # 2026-12-06: the prediction is the thing that is wrong mid-merge (5-8 cm short at relock
            # in every left merge), so judging the camera by its distance from the prediction threw
            # away the correct frames. The gyro is the referee instead: a fix whose heading matches
            # the gyro-predicted heading fitted the right lines, so its offset is believed after two
            # steady frames, at full weight. A fix with the wrong heading fitted the wrong lines.
            gyro_backed = heading_agrees and self.fix_frames >= config.POSE_CAMERA_GYRO_FRAMES
            if self.fix_frames >= 2 and (plausible or not self.locked or not merging
                                         or steady_enough or gyro_backed):
                blend = config.ODOM_CAMERA_BLEND if self.locked and plausible else 1.
                self.x += blend*(x-self.x)
                self.heading += blend*math.remainder(h-self.heading,2*math.pi)
                self.locked = self.corrected = True
        else:
            self.fix_frames = 0
        return self if self.locked else None

    def _check(self, lane, two_lines_only=False, full_when_both=False, one_line_limit=None):
        """Correct from a reading only if it agrees with the prediction for two frames running: within
        half a lane when both lines are seen, within LANE_JUMP_CM with one. Never a jump of a lane.
        two_lines_only: one-line readings are ignored."""
        agrees = False
        both = False
        if lane is not None and lane.lane_pos is not None:
            both = lane.left_lane_exists and lane.right_lane_exists
        if lane is not None and lane.lane_pos is not None and (both or not two_lines_only):
            x = lane.lane_pos * config.LANE_WIDTH_TRUE_CM
            limit = config.LANE_WIDTH_TRUE_CM / 2 if both else (one_line_limit or config.LANE_JUMP_CM)
            turn = math.remainder(lane.heading - self.heading, 2*math.pi)
            agrees = abs(x - self.x) <= limit and abs(turn) <= config.MERGE_POSE_HEADING_GATE
        self.fix_frames = self.fix_frames+1 if agrees else 0
        if self.fix_frames >= 2:
            # 2026-12-10: arriving, a reading with both lines is the best position there is: take it whole
            # (MERGE_SETTLE_CAMERA_FULL). At half weight the pose lagged the camera by 2-5 cm and settling
            # steered for the wrong spot.
            self.x += (1.0 if (both and full_when_both) else config.ODOM_CAMERA_BLEND)*(x-self.x)
            # 2026-12-10: arriving after a change the camera often sees one line, and its angle from
            # one line was ~20 deg off (run 22:25:59: "pointing in" while the car stayed 5-9 cm off
            # centre). The gyro keeps the heading then; only a two-line reading corrects it.
            if both or not getattr(config, "MERGE_HEADING_NEEDS_TWO_LINES", 0):
                self.heading += config.ODOM_CAMERA_BLEND*turn
            self.corrected = True


inertial = InertialMap()
