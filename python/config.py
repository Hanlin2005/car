# All tunable numbers in one place.
# The microcontroller pins are in sketch_r3/pins.h.

# --- What to run ---
# Modes are picked and started on the web page (http://10.194.91.71:8080).
# This only chooses which one is selected when the program starts.
# "web" (manual driving) also starts running right away; the others wait
# for the Run button.
# "drive" | "web" | "straight_test" | "duty_test" | "lidar_test"
MODE = "drive"

# --- Units ---
# Everything is in cm, cm/s and radians. (Only the camera's pixels and the MCU's PWM differ.)

# --- Robot geometry ---
WHEEL_BASE_CM = 13.97        # wheel centre to wheel centre, tape-measured: 5.5 in.
                             # Before 2026-11-28 this was 16.3, the EFFECTIVE value from two turn-test
                             # runs 2026-11-19 (medians 16.6 and 16.1 cm; the wheels scrub, so the
                             # effective base is larger than the measured one). With 13.97 the car
                             # turns ~15% less than before for a given command, and the encoder
                             # heading reads ~17% larger. If turns come out short, re-run the turn
                             # test and set the value it prints.
TRACK_CM = 13.97             # rear wheel centre to centre (old chassis value; measure on the new one)
WHEEL_ENCODERS_ENABLED = True   # Both wheel encoders are connected on this car.
CM_PER_TICK = 0.0935          # wheel circumference / encoder ticks per revolution.
                             # Calibrated 2026-11-19 from two tape-measured straight runs.
                             # Speeds before that date were really 1.9x what the numbers said.

# --- Speeds (cm/s) ---
# The page's speed slider sets these while a run is going.
# SLOW_SPEED stays half of CRUISE_SPEED.
CRUISE_SPEED = 30             # cm/s
SLOW_SPEED = 15
# Speed slider at 0 = OBSERVE: lane following runs completely (camera, planner,
# pose, pure pursuit, overlays) as if driving, but the wheels are
# sent 0, so the car stays put. Push it by hand and watch where it aims.

# --- Lane following (controller.py: encoder pose + path pure pursuit) ---
# The web page can change these two while a run is going.
VISION_CONTROL = True       # off: drive straight, ignore the lane lines
VISION_GAIN = 1.0           # scales pure-pursuit curvature. Page Strength can raise this
# Steering strength held at what it was tuned to in the old stretched unit (= 19.05 / 30). In real
# cm the textbook pure-pursuit curvature is 1.575x larger; this keeps the response the same.
# Set 1.0 for textbook pure pursuit (the car will then steer about 57% harder).
PURSUIT_GAIN_SCALE = 0.635
# How far ahead on the lane-center path to aim (cm, in the controller's lateral unit; see LANE_WIDTH_CM).
PURE_PURSUIT_LOOKAHEAD_CM = 28.575  # real cm ahead of the camera (was 45 in the old stretched unit; 60 before that)
MAX_OMEGA = 0.8              # rad/s, hardest turn allowed. Was 1.2: at 20 cm/s that stalled the
                             # inner wheel (below ~8 cm/s it sticks) and the car pivoted on it.
STEER_BAR_FULL = 0.3         # rad/s of turn that fills the steering indicator's bar (the car can turn up to MAX_OMEGA;
                             # the small corrections inside a lane are well under this, so they stay visible)
STEER_SHOW_MIN = 0.02        # rad/s: below this the steering indicator says "straight"
MAX_OMEGA_RATE = 6.0         # rad/s per second, how fast the turn rate can change
PURE_PURSUIT_DEADZONE_CM = 1.27  # ignore cross-track smaller than this (reduces fidgeting)
# Integral trim: a residual offset that pure pursuit (proportional, with the
# dead zone above) never quite removes, typically 2-4 cm after a merge because
# the caster is cocked the other way, is integrated into a target shift.
TRIM_KI = 0.5                # target shift per second per unit of offset error (3 cm error -> 3 cm shift in ~2 s)
TRIM_MAX_CM = 3.175        # most the trim may shift the target (real cm)
TRIM_BAND_CM = 6.35          # only integrate when the error is smaller than this (not mid lane-change)
# Heading-rate damping: steer against the car's heading CHANGING, not just
# its error. The caster sticks and then lets go, swinging the nose 30 deg in
# half a second; this counters the swing as it starts. 0 = off.
# OFF now: it differentiates the pose heading, which is the raw camera heading while the pose
# comes from the camera only (POSE_FROM_ENCODERS = False), and that turned the camera's noise
# into steering (simulation: 3-4 cm swing with damping 0.35-0.7, about 1 cm with 0).
HEADING_DAMPING = 0.0        # rad/s of turn per rad/s of heading rate (was 0.7 with the encoder pose)
# False: predict lane pose with measured forward speed and gyro yaw, then correct with the
# camera. The planner's distance for merges and blind travel uses nominal speed in this mode.
# True: predict from left/right encoder distances and correct with the camera.
POSE_FROM_ENCODERS = False
# Which encoders count as the distance driven: "both" (average), "left", "right" or "none".
# 2026-12-05: the PCB's right-wheel channel is unreliable (reverse dead, encoder doubtful), so
# only the left encoder is trusted. "none" freezes the wheel distance: the pose then comes from
# the gyro heading and the camera alone, and the planner advances paths at NOMINAL_SPEED_CMPS.
ODOM_WHEELS = "both"   # 2026-12-06: right encoder reads fine forward (duty, straight-line, Motor1 tests); the car never reverses
# How hard each good camera frame pulls the pose (1 = snap, 0 = encoders only). With
# POSE_FROM_ENCODERS = False it is the weight of each new camera reading (1 = use it raw).
ODOM_CAMERA_BLEND = 0.8      # camera-only pose: weight of each new camera frame (0.3-1.0 all stable in simulation). Was 0.6 with encoders, 0.25 before that. The caster yaws the car without the encoders seeing it,
                             # so the camera has to carry more of the heading estimate.
LANE_MAX_HEADING = 0.5       # rad (~30 deg). Larger headings are clamped, not discarded
SINGLE_LINE_HEADING_BAND_CM = 2.0   # one boundary seen and the car within this of sitting on it. 2026-12-08: was 5.08; with the
                                    # low camera one-tape frames are normal in a bend, and dropping their heading left the car
                                    # driving straight into the left tape (drive-20261208-030827).
                             # (|offset| ~ half a lane): the line runs under the camera and its
                             # slope is not a usable heading. Keep the offset, hold heading from
                             # odometry. Merge-left used to stall on the yellow line for ~3 s with a
                             # phantom 0.4 rad heading from exactly this (run 2026-11-22 21:28).
POSE_CAMERA_OVERRIDE_FRAMES = 4  # mid-merge, a camera fix steady for this many frames corrects the pose even
                                 # when it disagrees with the prediction by more than LANE_JUMP_CM (see motionmap)
LANE_JUMP_CM = 5.08        # offset jumping more than this in one frame is ignored...
LANE_JUMP_CONFIRM = 4        # ...unless it shows up this many frames in a row
MERGE_POSE_HEADING_GATE = 0.25  # radians of allowed disagreement with the predicted heading
POSE_CAMERA_GYRO_FRAMES = 2     # mid-merge, a camera fix whose heading agrees with the gyro (within
                                # MERGE_POSE_HEADING_GATE) corrects the pose after this many steady
                                # frames whatever its offset says: the gyro vouches for the fit, not
                                # the dead-reckoned prediction (2026-12-06, see motionmap)
MERGE_HANDOVER_AT_PATH_END = 1  # 2026-12-10: 1 = the lane change follows its planned curve to the end (the new
                                # lane's centre) before settling; 0 = hand over at MERGE_HANDOVER_FRACTION below
MERGE_CAMERA_LATE_SHIFT = 1     # 2026-12-10: past the middle of a lane change, readings with both lines may correct the
                                # position (gyro + wheels over-counted the sideways travel by ~4-7 cm in left changes)
MERGE_HEADING_NEEDS_TWO_LINES = 1  # 2026-12-10: arriving, only a reading with both lines may correct the heading
MERGE_HANDOVER_FRACTION = 0.25  # shift -> settle when the pose is within this fraction of a lane width
                                # of the new centre. Was 0.4 (hard-coded); the pose inherits less
                                # error at relock when the hand-over happens closer to the centre
LANE_LOST_TIMEOUT_S = 0.5    # camera gone this long -> UI "LANE_LOST" (still may roll on odom)
ODOM_BLIND_TIMEOUT_S = 1.2   # camera gone this long -> stop (odometry-only limit)
ODOM_BLIND_DISTANCE_CM = 30 # ... or this far driven without the camera, whichever comes first.
                             # Time alone let the car roll 67 cm past the end of the tape at
                             # 56 cm/s (2026-11-22). 30 cm still bridges the camera gap of a
                             # lane change (a few frames) at any speed the follower can hold.
DRIVE_START_DELAY_S = 3.0    # lane following waits this long after Run before moving
# --- Starting from a standstill (launch.py) ---
LAUNCH_ENABLED = 1           # 1: from rest, both wheels ramp up together until they move. 0: off
LAUNCH_START_PCT = 25.0      # duty % the ramp starts at
LAUNCH_RAMP_PCT_PER_S = 30.0 # how fast it climbs
LAUNCH_MAX_PCT = 75.0        # never ramps above this
LAUNCH_MOVE_CM = 0.4         # each wheel must travel this far to count as moving
LAUNCH_BLEND_S = 0.4         # then the steering is eased in over this long
LAUNCH_GIVE_UP_S = 0.8       # at the top this long with no movement seen: steer anyway
LAUNCH_STALL_S = 0.6         # both wheels frozen this long while driving: ramp again
STALL_BOOST = 1              # 2026-12-10 (user): while driving the duty never drops below MOVE_DUTY_MIN_PCT (80), and when the
                             # wheels stop turning it rises gradually until they move (launch.StallBoost), near boxes too
STALL_DETECT_S = 0.4         # wheels frozen this long while driving = stuck
STALL_MOVE_CM = 0.3          # wheel travel that counts as moving again
STALL_BOOST_PCT_PER_S = 25.0 # how fast the power climbs while stuck
STALL_BOOST_DECAY_PCT_PER_S = 10.0   # how fast the extra power eases off once moving
DRIVE_END_LOST_S = 1.2       # 2026-12-14: was 2.5 (75 cm blind); the tape-end rule below normally ends the run first. # no lane this long while following -> the run is over (end of the tape, or picked up)
TAPE_END_STOP = 1            # 2026-12-14: end the run where the tape visibly ends (modes: both tapes seen, reach short)
TAPE_END_REACH_CM = 35.0     # the fitted tape reaching less than this far ahead (open track: ~1 m) ...
TAPE_END_FRAMES = 8          # ... for this many frames in a row = the end of the track
TAPE_END_MARGIN_CM = 5.0     # stop this far short of the end
DRIVE_RESEEN_FRAMES = 3      # after the lane was gone > LANE_LOST_TIMEOUT_S, it must hold this many frames to count again
DRIVE_RAMP_S = 1.5           # reach cruise speed over this long after GO, so the caster lines up at low speed
DRIVE_RAMP_START = 0.4       # fraction of cruise speed at the first instant of the ramp
RECORD_DRIVE = True          # save camera frames + a CSV of each lane-following run in runs/
RECORD_MAX_FRAMES = 3000     # about 100 s at 30 fps, roughly 30 MB
# --- Obstacle distances (cm) ---
SLOW_DISTANCE_CM = 80         # something this close ahead -> drive slower
SIDE_CLEAR_DISTANCE_CM = 100   # side must be clear this far to change lanes
# The course, left to right, one letter per tape: R = the first tape colour (LEFT_LINE_HSV_RANGES,
# "red" inside the code), Y = the second (RIGHT_LINE_HSV_RANGES, "yellow"). The original course was
# "RYYR" (red | yellow | yellow | red, three lanes). 2026-12-06: a two-lane course on the tile floor,
# GREEN | PINK | PINK: pink is the first colour (its hue sits where red was), green the second.
COURSE_TAPES = "RYYR"        # 2026-12-10 22:25: red | yellow | yellow | red on the black mat, three lanes (user)
# COURSE_TAPES = "YRR"       # 2026-12-08 hallway course: NEON | PINK | PINK = two lanes
# How each tape channel is shown: display name, page colour (CSS), overlay colour (BGR).
# "red" is the first colour channel (LEFT_LINE_HSV_RANGES), "yellow" the second.
TAPE_DISPLAY = {"red": ("red", "#ff4040", (40, 40, 255)),          # 2026-12-10 22:47: mat course red|yellow|yellow|red
                "yellow": ("yellow", "#ffe030", (0, 225, 255))}   # (was pink/neon for the hallway course)
LANE_DRAW_COURSE = 1         # 2026-12-10: every course tape on the camera and top-down views, even standing still: thin solid =
                             # placed this frame, dashed = following from the placed ones (equal spacing, one vanishing point;
                             # top-down: parallel, LANE_WIDTH_CM apart); lane numbers L0.. ahead (the car's own in white). 0 = off
LANE_COUNT = len(COURSE_TAPES) - 1   # marked lanes on the course
LANE_TAPE_COLORS = tuple("red" if c == "R" else "yellow" for c in COURSE_TAPES)   # code names per tape, left to right (controller, lanepath)
START_LANE = 1               # the car starts here (0 = leftmost). 2026-12-08: the pink|pink lane.
LANE_CHANGE_TIMEOUT_S = 8.0  # stop if a lane change has not finished by then (was 4; too short at these speeds)
LANE_CHANGE_RAMP_S = 0.6     # the target slides over to the next lane over this long. 1.0 crossed at ~20 deg in
                             # 4 s / 100 cm of track; 0.6 aims for ~25-30 deg, the most the camera reads cleanly.
LANE_CHANGE_SPEED_FRAC = 1.0  # 2026-12-10 22:45: was 0.85; full cruise duty so a change is quicker (user: too slow). lane changes run at this fraction of cruise. Pure pursuit's turn rate scales
                             # with speed, so at half speed the car only crabbed ~3 cm/s and timed out.
TURN_KEEP_SPEED = 1          # 2026-12-10 (user): no slowing in lane changes, the sharp pass round a box or corners: they keep
                             # the drive duty (no SLOW_FRACTION near a box, no CORNER_DUTY_PCT cap, no
                             # approach braking while changing lane). Too-close stops still apply. 0 = slow down as before.
LANE_CHANGE_HANDOVER_CM = 30.0  # 2026-12-10 22:50: back to 30 (15 handed over still 9 cm off centre). in the new lane this far but not centred (a bend): finish the change anyway
AVOID_SAME_RANGE_CM = 25.0      # a second box is remembered once two sightings agree this closely ...
AVOID_SAME_SIDE_CM = 10.0       # ... in range and sideways
LANE_CHANGE_SETTLE_S = 0.2   # stay centered and nearly straight for this long
LANE_CHANGE_MAX_PATH_HEADING = 0.45   # maximum planned heading across the lane, radians
LANE_CHANGE_DONE_YAW_RATE = 0.15      # rad/s; finish only after rotation settles
LANE_JUMP_FRAMES = 2         # frames in a row the centre must read as the new pair before 'settle' starts
LANE_CHANGE_DONE_CM = 5.08 # centered: offset smaller than this
LANE_CHANGE_DONE_CAMERA_CM = 6.35  # and, when the camera has a confirmed lane, it must see the destination lane with an offset under this
LANE_CHANGE_DONE_HEADING = 0.20  # and heading smaller than this (radians, ~11 deg)
# Close-range obstacle stop. Keep in sync with STOP_DISTANCE_CM in sketch_r3/sketch_r3.ino.
ESTOP_DISTANCE_CM = 15
# Which modes the emergency stop applies to, and how long the wheels keep
# running with no command, are decided in sketch_r3/sketch_r3.ino (wantEstop,
# CMD_TIMEOUT_MS, WEB_TIMEOUT_MS). Bench tests leave the lidar staring at a
# wall, so the stop is off for those; "web" blocks forward itself instead.

# --- Microcontroller link ---

# --- IMU (BNO085) ---
IMU_SOURCE = "pi"            # Existing BNO085 on the Pi. Set to "off" if disconnected.
IMU_I2C_BUS = 1  # 2026-12-13: moved SDA/SCL to pins 3/5 (hardware bus) while debugging; was 3              # /dev/i2c-3 = software I2C from dtoverlay=i2c-gpio (pi/README.md)
IMU_ADDRESS = 0x4A
IMU_RATE_HZ = 50             # how often the Pi polls the sensor
IMU_MAX_FAILURES = 50        # consecutive read errors before the sensor is reopened

# --- Camera ---
CAMERA_SOURCE = "csi"        # "csi" = IMX219 ribbon camera on the Pi 5 (2026-12-12, NOT CALIBRATED: lens angle and poses are the webcam's), "usb" = USB webcam
CAMERA_INDEX = "/dev/v4l/by-id/usb-Suyin_HD_Camera_200910120001-video-index0"   # the webcam by its stable id: after a USB hub reset it came back as /dev/video1
                             # (2026-12-08). An int (0 = /dev/video0) still works here.
CAMERA_USB_MJPG = True       # ask the webcam for MJPEG: USB 2 bandwidth limits raw YUYV to a few fps at 640x480
# "none" | "180" | "horizontal" | "vertical". Use "180" if the ribbon cable
# forces the camera to be mounted upside down. Lanes must look right on the page.
CAMERA_FLIP = "180"
# Size asked of libcamera before scaling down to FRAME_WIDTH x FRAME_HEIGHT.
# 816x612 makes libcamera read the IMX219's full-view 1640x1232 mode; smaller
# requests pick the 640x480 mode, which crops the middle (zoomed in). Larger
# outputs (1632x1224 and up) run out of the board's 32 MB of camera memory.
CAMERA_SENSOR_WIDTH = 816
CAMERA_SENSOR_HEIGHT = 612
STREAM_FPS = 15              # the page's video and top-down view are redrawn at most this often. Lane detection and
                             # the controller still run on every frame; drawing and JPEG encoding cost ~14 ms each.
CAMERA_FPS = 30              # asked of libcamera. The camera made 60 fps, but the vision loop only used 12-25;
                             # the extra frames cost about a core and a half of software image processing
                             # (debayer), which the lane detector then had to share the board with.
FRAME_WIDTH = 320
FRAME_HEIGHT = 240
# Use the white balance that the original HSV tape ranges were calibrated with.
CAMERA_WHITE_BALANCE = True

# --- Lane detection (lane_detector.py) ---
# Three lanes: RED | YELLOW | YELLOW | RED
#   lane 0 (left)   = red left    + yellow right
#   lane 1 (middle) = yellow left + yellow right
#   lane 2 (right)  = yellow left + red right
# The detector tells the lanes apart by the colors of the pair it follows.
# OpenCV HSV: H 0-179, S 0-255, V 0-255. Red wraps around hue 0.
# Measured on the CSI camera with white balance on: red tape H 6-17,
# yellow tape H 35-40, both S 72-106. The gray floor is S ~13.
# 2026-12-06, tile floor, pale pink and teal-green tape (frame scratchpad/raw_pink.jpg): pink H 10-19,
# S 25-35 (!), V 185-230; green H 80-95, S 27-40, V 110-130; the grey tile S 8-23, V 120-150 with
# bright spots to V 220. Pink is told from the floor by saturation AND brightness together.
# The pink tape can have a blue cast under the hallway lights.
# 2026-12-10 22:25: red | yellow course again (user): the red/yellow ranges used until 12-06 (commit 8811a2e).
# Checked on live frames of the black mat: both yellow lines and both red lines found, lane middle steady.
LEFT_LINE_HSV_RANGES = [((0, 45, 50), (12, 255, 255)), ((150, 38, 50), (179, 255, 255))]  # dim red tape under hallway lighting
RIGHT_LINE_HSV_RANGES = [((22, 75, 90), (48, 255, 255))]  # yellow tape on the mat
LANE_HSV_BLUR = 0          # The distant red strips are only a few pixels wide in the CSI image.
LANE_RED_CLOSE = (9, 3)    # Join small gaps along the shallow red outer strips.
# The pink | neon hallway course (12-08 to 12-10):
# LEFT_LINE_HSV_RANGES = [((110, 22, 185), (175, 160, 255))]
# The outer tape channel covers green, neon yellow and bright amber strips.
# RIGHT_LINE_HSV_RANGES = [((40, 40, 90), (95, 255, 255)),
#                          ((20, 75, 180), (39, 255, 255))]
LANE_SECOND_FROM_REL = True  # second colour = HSV gate AND local-contrast mask (not OR)
# The red | yellow course, for reference:
# LEFT_LINE_HSV_RANGES = [((0, 50, 80), (19, 255, 255)), ((165, 50, 80), (179, 255, 255))]   # red
# RIGHT_LINE_HSV_RANGES = [((26, 50, 100), (45, 255, 255))]                                 # yellow
# A solid patch of tape colour is not tape (2026-12-05: the orange box 25 cm away was read as a red
# line on the right and the car steered into it; its hue 0-22 is inside the red range). A connected
# blob at least this wide AND this tall in the lane ROI, filling at least this fraction of its box,
# is erased from the colour mask before lines are fitted. Tape is a thin strip: narrow, or sparse
# in its bounding box when it runs diagonally.
LANE_SOLID_MIN_W_PX = 75   # 2026-12-12 IMX219: tape right in front of the car is wider in its picture (was 40)
LANE_SOLID_MIN_H_PX = 25
LANE_SOLID_MIN_FILL = 0.45
# 2026-12-10: the obstacle boxes are the same red as the red tape. 1 = before lines are fitted, erase the
# tape masks over each box (found with the OBSTACLE_* colours and shape tests) from its top to a little under
# where it meets the floor. The network had marked box bottoms as red (once yellow) lines.
LANE_ERASE_BOXES = 1
LANE_BOX_SIDE_PX = 2         # also erase this far left and right of the box (4 cut tape coming out from behind it)
LANE_BOX_BELOW_PX = 6        # and this far below its foot (the bottom edge the network marked as tape)
# Second way to find the tape, for dim or washed-out light where the fixed
# ranges above miss it: tape whose colour differs enough from the floor next to
# it (Lab units, floor noise is about 2-3). Used together with the ranges above.
LANE_RELATIVE_COLOR = False
LANE_REL_SECOND = "green"    # what the second colour is in Lab: "yellow" (b up) or "green" (a down)
LANE_REL_GREEN = 4.5         # how far a has to fall below the local floor for green (tile floor noise ~2.8 at p99)
LANE_REL_YELLOW = 7.0        # how far the yellow (b) has to rise above the local floor
LANE_REL_RED = 7.0           # how far the red (a) has to rise above the local floor. Not tuned yet:
                             # no frame with red tape in dim light has been measured
LANE_REL_FALLBACK_PX = 150   # only used when the fixed ranges above find fewer matching pixels than this
LANE_REL_MAX_FRAC = 0.09     # a relative mask lighting more than this fraction of the region is a
                             # colour edge in the scene, not tape: ignored (it also makes fitting slow)
LANE_REL_SCALE = 8           # the local floor colour is measured at 1/8 size ...
LANE_REL_SIGMA = 3.0         # ... and blurred this many (small) pixels
LANE_WIDTH_CM = 19.05        # REAL lane width, tape-measured: 7.5 in (the gap between the tapes; if the detector
                             # measures to the tape centres, 21.6 cm = 8.5 in is the centre-to-centre figure).
                             # Every lane-frame distance in the controller (offset, lookahead, deadzone, trim,
                             # done-thresholds, the lane-change target) is real cm.
                             # Until 2026-11-29 the controller used a stretched unit (one lane = 30) with the
                             # tuning done in it. Each tuned distance was rescaled by 19.05 / 30 = 0.635, and
                             # PURSUIT_GAIN_SCALE below (= 0.635) keeps the steering strength identical.
LANE_WIDTH_TRUE_CM = LANE_WIDTH_CM   # same thing now; kept as a name so older code and notes still read right
# Which lane the car is in is decided on the floor, not on the image: each
# tape line is mapped to the floor and its sideways distance from the car is
# matched against the RED|YEL|YEL|RED pattern. That works at any heading.
LANE_LOCATE_TOL = 0.35       # lane widths; how far a line may miss its slot and still count
LANE_PRIOR_TOL = 0.6         # lane widths: a floor-fit position farther than this from the drive loop's pose is
                             # only believed when both tape colours support it (lane_detector._locate)
LANE_SWITCH_HYST = 0.15      # lane widths past a line before the detector calls it the next lane (no flip-flop on the line)
LANE_REF_BEHIND_CAMERA_CM = 0  # judge the lane at this point behind the camera (0 = camera; set to the camera-to-axle distance to judge at the wheels)
CAMERA_HEADING_TRIM_RAD = 0.0   # 2026-12-12 IMX219 on the Pi 5: new mount, no trim measured. Webcam was 0.035
                                 # LANE_HORIZON_FIXED_FRAC); runs since 22:51 read 0.04 rad right at the lane middle. 22:50: On 8 straight stretches of the mat runs
                                 # (558 cm) the camera read 0.080 rad (4.6 deg) further left than the car drove (camera
                                 # turned on its mount?). It parked lane following ~3-9 cm right and made left changes end
                                 # 6-9 cm short (the gyro pose starts from this heading). 0 = off.
OFFSET_HEADING_CORRECTION = True  # bring the bottom-row offset back from the floor ~26 cm ahead to the camera
                                  # using the heading. Off, a car running with its nose a few degrees left
                                  # reads ~2 cm less offset than it has and the follower parks it that far
                                  # right of centre (replay of drive-20261206-193141: offset +0.6, floor fit
                                  # and tape measure +2.9). The floor fit was always corrected; this makes
                                  # the offset the follower steers on agree with it.
# --- Training photos (teammate's training_photos.py, 2026-12-08): raw frames saved a few times a second while a
# mode runs, into training_photos/<time>-<mode>/ next to python/. Values below are defaults I chose when the
# module arrived on the Pi without its config; adjust as needed.
TRAIN_PHOTOS = True          # collect photos during runs
TRAIN_PHOTO_PERIOD_S = 0.5   # at most one photo this often
TRAIN_PHOTO_MIN_CHANGE = 3.0 # mean pixel change (32x24 thumbnail) below which a frame is a repeat and skipped
TRAIN_PHOTO_QUALITY = 85     # JPEG quality
TRAIN_PHOTO_MAX_MB = 500     # stop saving when the folder reaches this
LANE_USE_NET = False         # Use the calibrated red/yellow color masks on the mat.
LANE_NET_THREADS = 2         # 2026-12-10: OpenCV threads for the lane network only (Pi 4: 1 = 62 ms, 2 = 44 ms)
LANE_NET_YELLOW_HUES = (40, 95)   # lane_net.py: tape pixels with this hue are the second (neon yellow-green) colour;
                                  # everything else the network marks as tape is the first (pink). Same hues as RIGHT_LINE_HSV_RANGES.
# 2026-12-10: ridge_tape.py finds tape as a strip brighter than the floor on both sides, scanning along rows
# and along columns (tape running across the image in a bend). Tried offline only; 1 = use it instead of the
# network and the colour ranges.
LANE_RIDGE = 0
RIDGE_TAPE_WIDTH_CM = 2.5         # tape width on the floor (photos 12-08/12-10: the network's marks are 2.5-3.2 cm)
RIDGE_SLANT_FACTORS = (0.7, 1.0, 1.6, 2.6)   # widths tried, as multiples of the tape width (tape at a slant is wider)
RIDGE_MIN_WIDTH_PX = 2
RIDGE_MAX_WIDTH_PX = 90
RIDGE_MAX_SIDE_PX = 12            # floor strip compared on each side, at most this wide
RIDGE_HORIZON_MARGIN_PX = 3       # only rows this far below the floor horizon (FLOOR_POSE)
RIDGE_MIN_CONTRAST = 12.0         # Lab lightness (0-255) the strip must beat the brighter side by
RIDGE_BLUE_HUES = (95, 130)       # blue calibration strips: this hue ...
RIDGE_BLUE_MIN_SAT = 120          # ... and at least this saturated (the pink tape's blue cast is ~40-110)
RIDGE_MIN_BLOB_PX = 12            # tape blobs smaller than this are specks
RIDGE_MIN_ELONGATION = 3.0        # a blob must be this many times longer than wide (ceiling-light glare is round)
LANE_ROI_TOP = 0.435  # 2026-12-14: keep this ~15 rows below FLOOR_POSE's horizon (89.4 -> row 104). At 0.52 (row 124, set for the old horizon 109) the detector saw only 40 cm of tape with the new mount and the car hunted. Was 0.52 (2026-12-12 IMX219: floor started at row ~110), 0.6 for the webcam
                             # frame read as a red line in the middle of the lane.
LANE_MAX_WIDTH_FRAC = 2.5    # widest first pair accepted (fraction of image width): the webcam sits low,
                             # so one lane is wider than the picture on the bottom row
LANE_RED_MAX_SLOPE = 7.0     # Red outer strips can cross the frame near the horizon.
LANE_TAPE_MIN_ROWS = 12      # a line needs this many image rows of tape
LANE_TAPE_MAX_WIDTH_PX = 70   # 2026-12-12 IMX219: tape right in front of the car is wider in its picture (was 45)
LANE_TAPE_TOL_PX = 3.0       # how far a run's middle may sit from a line and belong to it
LANE_TAPE_MAX_GAP_ROWS = 8   # a bigger break than this ends a line
LANE_TAPE_MAX_LINES = 3      # most lines looked for per colour
LANE_LINE_MAX_SLOPE = 4.5    # 2026-12-12: back on (user). inf since 12-10 let a corner's sideways leg pass as a lane line
                             # (100-300 cm offsets in the blind frames). Flat lines still feed the tape tracer and corner sighting.
                             # 2026-12-09: a fitted line flatter than this (px across per px down, 9 = 84 deg
                             # from vertical) is tape running across the image: no lane geometry from it.
                             # 2026-12-10: was 4.5. A floor line X cm to the side has slope X / lens height
                             # (4.6 cm), so 4.5 dropped all tape past ~21 cm: the next lane's far line (28.5 cm)
                             # was never kept and lane changes lost their lines. 9 keeps tape to ~41 cm.
LANE_TAPE_TRIES = 150        # random line guesses per search
LANE_RELEARN_FRAMES = 12      # lines in view that the floor model cannot place for this many frames in a row: forget the
                             # learned lane width and horizon and learn them again (the car was lifted and put down).
                             # Was 30, which at the 12-14 fps the vision loop ran at meant over 2 s.
LANE_FORGET_S = 1.0           # no lane lines at all for this long (the car was lifted): forget the learned lane
                             # width and horizon, so the first good frame after it is put down relearns them.
LANE_DEFAULT_WIDTH_FRAC = 1.4   # lane width guess (fraction of image width) before both lines seen
LANE_MIN_WIDTH_FRAC = 0.4       # narrower than this = bad detection, don't learn it (a real lane is ~0.7-0.9 here)
LANE_HORIZON_FRAC = 0.455   # 2026-12-12 IMX219 on the Pi 5: row 109.3. Webcam was 0.43
LANE_HORIZON_MIN_FRAC = 0.28 # only learn a horizon inside this band of the image height. A wrong
LANE_HORIZON_MAX_FRAC = 0.52 # pair mid lane-change once taught row 52 of 240 (true ~105) and the
                             # floor fit then rejected the real pair until the next Run (2026-11-22).
CAMERA_HFOV_DEG = 62.2   # 2026-12-12 IMX219 on the Pi 5: lens spec; f*height 1468 agrees with wheel travel (1460). Webcam was 31
                             # smaller focal nearly doubles the camera heading the controller was tuned on. The corner sighting uses CORNER_POSE.
SHOW_LANES = True            # draw the detected lines on the camera video

# --- Orange obstacles (obstacle_detector.py) ---
# Color segmentation: orange pixels -> blobs -> floor distance from the blob's
# bottom edge (same camera pose the lane detector learns from the tape).
# The orange box is brighter and more saturated than the wooden door in the
# current hallway. Blob shape checks reject thin floor tape.
OBSTACLE_HSV_RANGES = [((8, 150, 120), (22, 255, 255))]   # 2026-12-13 20:40: S 205->150, V 180->120 so the SHADED faces of an orange piece count too (the low wedge was only its lit top strip: a thin wide blob, rejected). Yellow tape S~110, red tape H 2-7 still excluded.   # 2026-12-13 17:20: top 16 -> 22 for the bigger orange obstacle (H 13-21); yellow tape is H 24-31 at S ~110, so S >= 205 keeps it out.   # 2026-12-13: H >= 8. Red tape under the car is H 2-7 at S 254 (it stopped a run); box is H 8-14
OBSTACLE_BASE_HSV_RANGES = [((0, 220, 100), (16, 255, 255)), ((175, 220, 100), (180, 255, 255))]  # the dark foot of a box
OBSTACLE_BASE_MAX_ROWS = 3     # 2026-12-13: the dark-foot walk below a blob may add at most this many rows (reflections)
STARTUP_VIEW_AFTER_GO_S = 0.5  # 2026-12-13: the countdown obstacle map is used this long after GO (was 2.5 s)
OBSTACLE_MAX_TALLNESS = 3.5  # an orange blob more than this many times taller than wide is not a box (door frame)
OBSTACLE_WOOD_BESIDE = 0.85 # a tallish blob with this much orange/brown right beside it is part of the wooden door
OBSTACLE_MIN_WIDTH_PX = 6  # 2026-12-13: was 10; the 3 in obstacle is 9 px wide at 60 in.   # blobs thinner than this are tape or noise, not a printed obstacle
OBSTACLE_ROI_TOP = 0.30      # ignore the top 30% of the image (tall objects still reach below it)
OBSTACLE_MIN_AREA_FRAC = 0.0005  # 2026-12-13: was 0.002 (154 px); 68 px at 60 in. No false hits on 10 box-free frames.   # blobs smaller than 0.2% of the frame are noise
OBSTACLE_MAX_ASPECT = 10.0   # 2026-12-14: 10 so a barrier lying across two lanes (8x wider than tall at 1 m) is seen; was 5. # 2026-12-13: was 2.5; the low wedge obstacle is ~3x wider than tall from the low camera. # wider than 2.5x its height = a streak on the floor, not an object
OBSTACLE_MIN_FILL = 0.30     # blob must fill this much of its bounding box (a diagonal tape line fills ~0.1)
OBSTACLE_BOTTOM_WIDTH_FRAC = 0.6   # floor-contact row = lowest row still this wide (cuts the reflection tail under a box)
OBSTACLE_MIN_HEIGHT_CM = 1.2   # 2026-12-13: was 2.5; the estimate uses the fitted lens height (3.4 cm, lower than real) and read the ~5 cm wedge as 1.7-1.8. Tape estimates ~0. # 2026-12-12: a blob standing less tall than this is tape on the floor, not a box (boxes ~5 cm)
OBSTACLE_MAX_RANGE_CM = 250   # blobs that map farther than this on the floor are dropped
SHOW_OBSTACLES = True        # draw obstacle boxes on the camera video

# --- Avoiding camera obstacles (planner.py) ---
# The nearest orange obstacle in each lane feeds the planner. One in this
# lane counts like anything ahead (SLOW_DISTANCE / STOP_DISTANCE above) and,
# with AUTO_AVOID, starts a lane change to a free neighbour. The planner
# remembers the lane it left and merges back once the odometer says the
# car is past where the obstacle was.
AUTO_AVOID = True            # change lanes on our own around an obstacle in this lane
AVOID_FORWARD_CLEARANCE_CM = 30  # forward clearance used to plan a pass around an obstacle
AVOID_DISTANCE_CM = 105      # 2026-12-14: was 140. At 4 ft one pixel is 0.4 in sideways and a box in the next lane read as straddling the line (run 024403); the 75 cm curve needs ~80 cm, so 105 loses nothing. # start the lane change when the obstacle is this close ahead
AVOID_LATERAL_ERR_FRAC = 0.05  # 2026-12-14: a box has to reach into the car's strip by more than this fraction of its range to count as in the lane (far-range lateral jitter put a lane-2 box in lane 1, run 024403)
AVOID_CONFIRM_FRAMES = 3     # the first avoidance needs this many in-lane sightings in a row
AVOID_LATERAL_ERR_MAX_CM = 3.0  # 2026-12-14: cap on that allowance for the in-front test (a box read this far inside the wheel line still stops the car)
                             # (a change takes ~40 cm of track at cruise; STOP is at 30 cm)
AVOID_LANE_BLOCKED_CM = 120   # a lane with an obstacle closer than this ahead is not a destination
AVOID_RETURN = False         # merge back into the lane the car left. Off since 2026-12-07 (user): after a pass
                             # the car stays in the lane it moved to
AVOID_RETURN_MARGIN_CM = 32  # drive this far past where the obstacle was first (box depth + car length;
                             # 50 until 2026-12-06, the 12.6 cm box and a 17.8 cm car need 30)
AVOID_WEAVE_GAP_CM = 90      # a box in the destination lane closer than this beyond mine leaves no room to
                             # pass and merge back before it, so that side is not taken
AVOID_YAW_PREVIEW_S = 0.4    # check footprint as measured and commanded turns develop
AVOID_CLEARANCE_CM = 2.0     # clearance beyond the outer wheel and the observed obstacle edge
# The sharp pass, used when the smooth curve does not fit: turn on one wheel, drive straight, turn back.
AVOID_TURN_DUTY_PCT = 74.0   # drive duty cap through a sharp obstacle pass and its settling phase
AVOID_BLOCKED_STOP_CM = 40.0   # no free lane or no safe path: wait this far short of the obstacle
BLOCKED_RELEASE_FRAMES = 12    # 2026-12-14: parked for an obstacle, the car drives on only after this many clean frames (both tapes, nothing within AVOID_BLOCKED_STOP_CM)
OBSTACLE_NEAR_AREA_PX = 3000   # 2026-12-14: a blob this big (px, of 320x240) counts as an obstacle even when a side edge clips it: a box under the nose, not a chair off the track
AVOID_TURN_START_MIN_CM = 20.0  # minimum obstacle distance to start a sharp pass
AVOID_TURN_MARGIN_CM = 4.0   # finish the shift this much earlier still (reaction delay, wheel scrub)
AVOID_SPARE_CM = 4.0         # aim this much past the clearance when the box reaches into the next lane.
                             # 1.5 until 2026-12-05: a 12.6 cm box 1 cm right of centre needed a 19 cm shift and
                             # the car had 16 with 16 deg of yaw when the touch check stopped it alongside the box.
AVOID_TOUCH_CM = -1.5        # during the sharp pass, stop only if the car gets this close to the box.
                             # Negative = tolerate that much modelled overlap: the footprint's rear corner is a
                             # sharp rectangle and the pose is only good to a few cm (was 0.5).
AVOID_TURN_DONE_RAD = 0.08   # heading tolerance before handing over to lane following
AVOID_TURN_DONE_LATERAL_CM = 2.0      # axle must also reach the planned passing position
AVOID_TURN_RETURN_LOOKAHEAD_CM = 26.0  # aim back along the lane as lateral error closes
AVOID_TURN_RETURN_RATE = 4.0          # maximum return turn-rate command change, rad/s²
AVOID_TURN_REVERSAL_RAD = 0.14        # unwind toward neutral around small predicted overshoot
OUTER_TAPE_DUTY_PCT = 74.0            # throttle cap at the outer tape during lane following
OUTER_TAPE_LOOKAHEAD_CM = 15.0        # anticipate outward heading over this distance
OUTER_TAPE_RECOVERY_SPAN_CM = 2.0    # distance over which to bring edge recovery up to full
OUTER_TAPE_RECOVERY_GAIN = 0.8        # extra lane-centering gain at full edge recovery
AVOID_PREFER_SIDE = "right"  # from the middle lane, pass on this side unless the box clearly sits on
                             # it (its position is more than AVOID_SIDE_MARGIN from the lane centre)
AVOID_SIDE_MARGIN = 0.20     # lane widths. Below this the box counts as centred and the preference wins
AVOID_RETURN_DWELL_S = 1.0   # stay centred in the new lane at least this long before merging back
AVOID_RETURN_RELAXED_S = 2.5 # waited this long past the return point with the offset small but the heading
                             # never under AVOID_RETURN_HEADING (the red|yellow pair reads a steady
                             # 0.1-0.17 rad bias): merge back anyway
AVOID_RETURN_CENTRED_CM = 2.54  # centred: offset smaller than this ...
AVOID_RETURN_MIN_TAPE_CM = 60  # no merge back while the fitted tape ends closer than this (reach is ~80 cm)
LANE_CHANGE_BLIND_S = 1.0    # arriving in the new lane with no believable camera reading for this long stops
                             # (without the gyro pose: no tape at all for this long)
LANE_CHANGE_OVERRUN_CM = 40.0  # stop if the crossing has not reached the new lane this far past the curve's end
AVOID_RETURN_HEADING = 0.10  # ... and heading smaller than this (rad) for the whole dwell
LANE_CHANGE_PATH = True      # follow a planned S-curve (lanepath.py) instead of sliding the target
                             # over LANE_CHANGE_RAMP_S. The curve is laid along the odometer when the
                             # change starts and translated when the camera locks the new lane.
LANE_CHANGE_LENGTH_CM = 75  # 2026-12-10 22:45: was 80. 75 = peak radius 51 cm, the right lock is 44 cm; 70 would be AT lock.
LANE_CHANGE_DOUBLE_SHARPNESS = 1.6  # 2026-12-14: the two-lane crossing uses at least this Merge sharpness (66 cm curve) whatever the page's one-lane Merge is
LANE_CHANGE_DOUBLE_CLEARANCE_CM = 6.0  # 2026-12-14: the two-lane crossing's sweep keeps this much round every box (one-lane: AVOID_CLEARANCE_CM); the car tracks the S 7-8 cm wide
LANE_CHANGE_DOUBLE_STRETCH = 1.3   # 2026-12-14: the two-lane curve may be this much longer than its sharp 66 cm when there is room (longer = longer in the blocked middle lane)
OBSTACLE_DEPTH_CM = 25.0           # 2026-12-14: every obstacle is taken to reach this far back from its front face in the path sweeps (set to the longest barrier in use)
                            # track length of the S-curve at Merge 1.0x (odometer cm). Merge 2.0x
                             # halves it. With the path on, the Merge slider only sets this length.
PLAN_SHOW = True             # draw the followed path and the lookahead point on the video and top-down view
PLAN_RANGE_CM = 100          # how far ahead the path is drawn (true cm)
MERGE_SLOWDOWN = 0.0         # how much a sharper merge also slows down: speed during the change is
                             # cruise / Merge**MERGE_SLOWDOWN (never below SLOW_SPEED). 1.0 means
                             # Merge 2.0x crosses in half the track at half the speed, so the turn
                             # rate the wheels need stays about the same and MAX_OMEGA is not hit.
                             # 0 keeps cruise speed through the change (old behaviour).
# --- Steering (ackermann.py, steering.py) ---
# The planning code asks for a speed and a curvature (1 / turn radius, + = left). That becomes a
# front wheel angle, atan(wheelbase * curvature), sent to the servo and to the Arduino. The gyro can
# trim the angle a little: see GYRO_TRIM at the end of this file. The turn-rate caps (MAX_OMEGA and
# friends) still limit what the lane follower asks for.
# --- 90 degree corners (corner.py) ---
CORNER_NET = 0               # 2026-12-12: the trained corner network (python/corner_net.py, corner_net.onnx; trained by
                             # train/cornernet). 0 = off. 1 = its sighting fills in when the geometry finds none.
                             # 2 = its sighting replaces the geometry's. Either way its reading shows on the overlay.
CORNER_NET_MIN_P = 0.80      # the network's class probability a sighting needs
CORNER_NET_MAX_CM = 85.0     # ignore network distances beyond this (the kink is not in view farther out)
CORNER_NET_THREADS = 1       # OpenCV threads for the network (it is small: ~6 ms on the Pi 4 on one thread)
CORNER_TURN = 0              # 1 = use the scripted gyro turn. The remembered white lines steer with BEND_PATH.
CORNER_POSE = (265.0, 89.4, 5.34)   # 2026-12-14: new camera attachment, same as FLOOR_POSE. Was (265.0, 109.3, 5.54)   # 2026-12-12 IMX219 on the Pi 5: same pose as FLOOR_POSE. Webcam was (296.0, 161.5, 4.45)
                             # 19-79 cm, rms 2.2 cm. The old FLOOR_POSE (694/138/4.6) reads 11-18 cm long under 60 cm. Used by
                             # the corner sighting only until the lane code is re-verified with it (HFOV would be 57 deg, not 31).
CORNER_SIGHT_TAIL = 0        # 2026-12-12 02:40: off. The tail walk fired on 2 of 10 frames at speed and wandered (see
                             # LANE_TRACE). The sighting is now the INSIDE TAPE'S END: where the straight fit stops,
                             # which tape stops first = the direction, on every frame with both tapes (lane_detector
                             # _turn_direction, CORNER_POSE, CORNER_VERTEX_ROWS). 1 = the tail walk again.
CORNER_END_MEDIAN_FRAMES = 5 # 2026-12-12: tape ends and the turn direction from the median of this many frames
CORNER_DIR_MEMORY_S = 1.5    # with only the inside tape left in view, keep the direction seen within this long
CORNER_STOP_TEST = 0         # 2026-12-12 (user): 1 = TEST: at a sighted corner the car drives on until the camera lens is over
                             # the kink and STOPS there (no turn), status "stopped at the kink: measure". Tape-measure lens
                             # to kink = the error of sighting + dead reckoning + stopping distance. 0 = turn the corner.
CORNER_STOP_TEST_EXTRA_CM = 0.0  # drive this much farther (+) or stop short (-) in the stop test, to trim what you measure
OVERLAY_ONLY = ""      # 2026-12-12 debugging: "violet" = the camera video shows ONLY the pixels the corner-marker
                             # colour mask catches (magenta tint), nothing else; "" = the normal overlay
CORNER_MARK = 0              # 2026-12-14 demo: 0, straight course only (was 1). # 2026-12-12: 1 = a third tape colour marks the corner legs (user: violet tape, allowed on the
                             # course). Violet beside the end of a red/yellow tape counts as that tape's sideways leg.
CORNER_MARK_HSV = ((114, 100, 120), (135, 255, 255))   # violet tape as the HBV camera sees it: hue 118-128, sat 80-180, value 127-247 (measured 02:5x on 2357 px); the dark mat's bluish tint is hue 104-140 but value < 115 and sat ~75, and the mat's sheen beside the lane is hue 126-133 / sat 80-91 / value 137-152: SATURATION >= 100 and value >= 120 separate both (measured 04:1x: band 1679 px kept, sheen 4 px) (mat 11-14,
                             # locker 100-120, yellow 26-45, red 0-19/165+); measured 2026-12-12 02:3x
CORNER_VERTEX_ROWS = 4.0     # the straight fit ends this many rows short of the corner's vertex (the two tapes merge into
                             # one blob there and give no centreline samples): 3-7 rows on the 12-12 frames
LANE_TRACE = 0               # 2026-12-12 02:40: 0 = no tape tracing past the straight fit (the hallway-curve walker of 12-09;
                             # on the mat's sharp corners it hopped between the leg and the far tape every frame: the
                             # wandering green curve / bend radius). 1 = trace again (hallway curves).
LANE_MIN_SPAN_ROWS = 28      # 2026-12-12: a followed line shorter than this many image rows is a stub (the last bit of tape
LANE_SHARED_VANISHING = 0    # 2026-12-14: 1 = short tape fits take their direction from the longest line's vanishing point (lane_detector._share_vanishing_point). OFF: on this wide lens the tapes near the image corners do not share the mid-distance vanishing point (barrel distortion: near-left yellow implies row ~115 vs 89), so it helped some outer-lane frames and hurt others. Needs undistortion first.
LANE_SHARED_VANISHING_RATIO = 0.6  # a line shorter than this fraction of the longest one is constrained
                             # before a corner, 10 in out: 21 rows). A lane made only of stubs is not reported. Straight
                             # tapes span 60-80 rows.
LANE_END_STANDDOWN_CM = 0.0  # 2026-12-14 demo: 0 = off (a covered stretch looks like a tape end). Was 30.0 # 2026-12-12: once the inside tape's end is this close (12 in), the straight parts left in view
                             # are stubs: the detector reports NO LANE instead of fitting a lane to them (the +16/-9 deg
                             # heading flips 10 in before the kink). The corner is driven from memory by then. 0 = off
CORNER_ANGLE_DEG = 90.0      # how far to rotate
CORNER_ANGLE_FROM_SIGHT = True   # rotate by the bend angle measured when the corner was sighted (2026-12-08)
CORNER_ANGLE_MIN_DEG = 30.0      # ... clamped to this range; CORNER_ANGLE_DEG is used when no angle was measured
CORNER_ANGLE_MAX_DEG = 120.0
# CORNER_RADIUS_RIGHT_CM / LEFT_CM (how far before the new lane's centreline the turn starts) are below.
CORNER_CAMERA_TO_AXLE_CM = 0.0   # camera to drive axle, along the car. 2026-12-05: the lens sits directly above the axle (was an 8 cm guess)
CAMERA_LATERAL_OFFSET_CM = 0.5  # 2026-12-14: new camera attachment; car centred by ruler read +2.4 cm with -1.9 -> lens 0.5 cm right of the centreline. Earlier: -1.9  # 2026-12-13: car centred by ruler in lane 1 read L 3.0 in / R 4.5 in -> lens 1.9 cm LEFT of centre. lens sideways from the car's centreline, + = lens to the RIGHT of it. The
                                 # detector measures everything from the lens; this shifts offsets and the
                                 # floor fit to the car's centre. CALIBRATE: put the car centred in a lane by
                                 # ruler (same distance from each tape to the same point on each side of the
                                 # car), read "car X cm right of centre" on the bird's-eye, and set this to X.
                                 # 2026-12-06: after merges the car sat ~2.5 cm right while the camera read ~1.
CORNER_DUTY_PCT = 80.0       # duty during the whole corner (never above the page's Duty). 45 until 2026-12-06:
                             # under the ~70 % torque floor the approach crawled, yawed 50 deg on the caster and
                             # never reached the turn point
# The circle the rear axle drives with the wheels at full lock, which is how a corner is turned. The turn
# starts this far before the new lane's centreline (corner._to_turn_from). 2026-12-08: recorded right turns
# drove 35-39 cm, the calibration circles say 44 right and 34 left. Until then the code assumed 7 cm (the
# old car pivoting on a wheel) and turned far too late.
CORNER_RADIUS_RIGHT_CM = 44.0   # 2026-12-12: = right lock radius (16.5 cm / tan 20.4 deg); _rotate drives full lock
CORNER_RADIUS_LEFT_CM = 34.0
CORNER_START_LATER_CM = -5.0     # 2026-12-12 03:30: start the arc 5 cm (2 in) early: the servo answers ~0.35 s late (STEER_DELAY_S)
                                 # and the stop test showed sighting + odometry within an inch. + = later, - = earlier
CORNER_AIM_AFTER_DEG = 20.0  # after rotating this far, both lines of the new lane may reset the target
CORNER_AIM_MIN_DEG = 40.0    # a camera target below this is the old lane or noise ...
CORNER_AIM_MAX_DEG = 135.0   # ... and so is one above this
CORNER_AIM_FRAMES = 3        # consecutive frames that must agree ...
CORNER_AIM_SPREAD_DEG = 8.0  # ... to within this
CORNER_AIM_MAX_HEADING = 0.35  # rad: the pair has to be seen this nearly square-on, in the expected lane, placed
                               # on the course (the detector's geometry is unreliable at larger angles)
CORNER_NO_ROTATION_S = 2.5   # this long into the rotation ...
CORNER_NO_ROTATION_DEG = 10.0  # ... with less than this measured: stop the run
CORNER_COAST_S = 0.15        # stop rotating this early (times the current rate): the car keeps turning
CORNER_HEADING_GAIN = 2.0    # approach / exit: rad/s per rad of remembered heading error
CORNER_OFFSET_GAIN = 0.03    # approach / exit: rad/s per cm of remembered offset
# Seeing it. Distances are from the camera on the detector's floor map.
CORNER_RANGE_CM = 70.0       # ignore tape farther than this
CORNER_ARM_CM = 75.0         # remember a corner once it is this close. 2026-12-12 02:10: 75 (29.5 in): on the recorded
                             # approaches the tail sighting fires between ~29 and ~17 in (the drive that stopped: 25-31 then 21,
                             # then nothing). 3 agreeing sightings within CORNER_MATCH_CM arm the turn.
CORNER_REFINE_MIN_CM = 26.0  # closer sightings than this no longer move the turn point
CORNER_FIT_CM = 9.0          # length of straight tape used as the reference line
CORNER_NEAR_GAP_CM = 16.0    # a tape must begin within this of the nearest visible floor (it may enter from the side)
CORNER_ONSET_CM = 2.5        # sideways departure that marks the start of the bend
CORNER_MIN_DEV_CM = 7.0      # the tape must depart at least this far ...
CORNER_MIN_ANGLE_DEG = 33.0  # ... and run off at least this steeply
CORNER_MIN_POINTS = 20       # fewer square cm of one colour of tape than this: nothing to follow
# Second way to sight a corner (2026-12-05): the fitted tape simply ends ahead. The corner finder
# above missed the test corner (the mask splits at the kink) while the tape extent fell 80 -> 55 ->
# 44 -> 36 cm. When no proper sighting exists and the tape ends within CORNER_TAPE_END_CM, a sighting
# is made at that distance in CORNER_TAPE_END_DIRECTION (+1 right, -1 left: the course's corner).
# 0 turns this off.
CORNER_TAPE_END_CM = 75.0    # 2026-12-12 02:20: 75 (was 45). The inside tape's end + which tape ends first is a sighting on EVERY
                             # frame with both tapes (read 30/26/23 in at true 31/27/23); the tail sighting fired on 2 of 10 frames at speed
CORNER_TAPE_END_DIRECTION = 0    # 2026-12-06: 0 = take the direction from the tape (kink side, or which
                                 # tape ends first) and make no sighting when neither says; was 1 (always right)
CORNER_INSIDE_SHORTER_CM = 8.0   # the inside tape has to end this much nearer than the outside one to count
LANE_EDGE_MARGIN_PX = 14         # a tape whose farthest sample is this close to the frame's side has left the
                                 # picture, not ended: no reach for the corner cues
CORNER_TAPE_END_MIN_CM = 18.0    # a corner sighting closer than this is not one (the view starts ~20 cm out)
CORNER_SIGHT_HEADING_TOL = 0.3   # a sighting whose heading estimate differs from the lane's by more (rad) is dropped
CORNER_CONFIRM_FRAMES = 3    # 2026-12-12: 3 (was 4): the 22->15 in window is ~5 frames at 30 cm/s.    # sightings that must agree ...
CORNER_MISS_FRAMES = 3       # ... with no longer gap than this between them
CORNER_MATCH_CM = 14.0       # how far a sighting may differ from the expected distance. 2026-12-12: 14 (was 9): the tail
                             # sighting's range noise on the calibration frames was -8/+6/-4 cm
# Giving up (the car stops and stays stopped).
CORNER_APPROACH_TIMEOUT_S = 5.0
CORNER_TURN_TIMEOUT_S = 6.0
CORNER_GYRO_TIMEOUT_S = 0.3
CORNER_EXIT_MAX_CM = 45.0    # this far after the turn with no lane
CORNER_EXIT_FRAMES = 2       # good frames in a row that hand back to the camera
CORNER_EXIT_HEADING = 0.35   # rad: a camera heading farther than this from memory is ignored
CORNER_EXIT_OFFSET_CM = 10.0  # ... and the car must be this near the new lane's center to hand back
CORNER_EXIT_ONE_LINE = True  # hand back on a plausible single-line fix too (low webcam, 2026-12-08)
CORNER_COOLDOWN_CM = 30.0    # no new corner until this far past the last one
CORNER_ASSUMED_SPEED_CMPS = 20.0   # used only if the encoders read nothing (Dec 2 runs: about 20)
CORNER_ENCODER_TIMEOUT_S = 0.4     # encoders frozen this long while driving -> use the assumed speed
CAMERA_LIGHT_THRESHOLD = 45  # average camera luminance (0–255) that turns on the lamps
BASE_DUTY_PCT = 60.0         # duty % both wheels share in lane following (page slider). 0 = observe: wheels off
# 2026-12-10 23:15 (user): lane following back to the Dec 8 aim, pure pursuit on the straight lane fit.
# White-line aim, bend path, bend aim and bend feedforward all off (set any back to its old value to undo).
BEND_FEEDFORWARD = 0.0       # lane following steers into a visible bend ahead: this fraction of speed * curvature (0 = off).
                             # 2026-12-09: 0 -> 0.5, the car steered for the chord and reached curves late
BEND_AIM = 0.0               # 2026-12-09: pure pursuit's target moves onto the visible curve at the lookahead
# 2026-12-12 (user): on again. With the IMX219's wide view the aim was there on ~95% of replayed frames, mostly from two lines.
FOLLOW_WHITE_LINES = 1       # 2026-12-10: 1 = lane following steers at the middle of the white lines shown on the
                             # page when it can (else the pink-line aim, as before); 0 = never. Turned on 12-10
                             # evening at the user's request, after FLOOR_POSE was measured (it was off because
                             # one mapped line alone pointed the wrong way with the old camera calibration).
WHITE_LINE_MIN_LINES = 1     # 2 = needs a line each side that agree; 1 = one line will do. 1 since 12-10: the
                             # camera seldom has both lines in view, and one-line aims replayed onto the tape.
WHITE_LINE_LOOKAHEAD_CM = 40.0   # 2026-12-10: the white-line aim is the lane middle this far from the camera. The
                             # camera sees no floor under ~32 cm and a lane line only from ~41 cm, so the old
                             # 28.6 (PURE_PURSUIT_LOOKAHEAD_CM) almost never had a point there.
WHITE_LINE_GAIN = 1.0        # curvature gain while doing that (1 = the circle through the aim point)
WHITE_LINE_MAX_AGE_S = 0.35  # ignore a middle point older than this
BEND_PATH = 0                # 2026-12-14 demo: 0, straight course only; a 1 ft cover on a tape read as a bend and the car steered for it (run 023818). Was 1. # 1 = in a bend, follow the white-line middle laid down on the wheel-and-gyro map
                             # (bend_path.py) and keep following it while the camera loses the lines, as a lane
                             # change follows its planned path. 0 = bends steered as before.
BEND_PATH_LOOKAHEAD_CM = 40.0  # pure pursuit along the laid middle, this far from the rear axle, after moving the car
                             # on by STEER_DELAY_S. A closed-loop check (car turning no tighter than 44 cm right,
                             # 0.35 s late, 45 cm/s) stayed within 7 cm of a 20 cm radius bend's middle at 40; 25 cm
                             # went 16 cm off, and with no allowance for the delay it went 25 cm off.
BEND_PATH_MAX_AGE_S = 2.0    # a laid middle the vision thread has not refreshed for this long is not followed
BEND_DUTY_FRACTION = 0.90    # start a bend at 90% of the selected cruise duty; add power if stalled
BEND_RELOCK_MAX_CM = 10.0    # after the remembered path runs out, this far to find the exit lane
BEND_RELOCK_TIMEOUT_S = 0.5  # ... or this long, whichever comes first
BEND_EXIT_FRAMES = 3         # aligned camera readings in a row before restoring cruise duty
WHITE_LINE_MAX_SIDE_CM = 20.0   # ignore a middle point farther to the side than this
WHITE_LINES_FROM_FRAME = 1   # the page's white lines are fitted from the newest frame (tape_lines.FrameLines),
                             # not from the 2 cm square map, which drew them about 2 s late and off the tape
TAPE_LINES_SPLINE = 1        # keep the white lines between frames as splines
BEND_BLIND_HOLD_CM = 40.0    # 2026-12-09: keep the last seen bend (aim shift + feedforward) this far with no camera
                             # (lane_detector bend_offset_cm). 1 = on the curve, 0 = aim at the straight fit as before
BEND_LOOKAHEAD_CM = 65.0     # only use visible tape samples within this distance
BEND_SLOW_RADIUS_CM = 85.0   # start reducing duty at this radius
BEND_TIGHT_RADIUS_CM = 30.0  # give the full reduction at or below this radius
BEND_MIN_FRACTION = 0.60    # fraction of the requested duty on a tight bend
BEND_RELEASE_PER_S = 0.6    # restore duty gradually as the bend clears
# Stop instead of driving a bend or corner (testing merges on a short straight, 2026-12-05).
# 1: the run ends, wheels off, once STOP_AT_BEND_FRAMES frames in a row show any of: the fitted
# tape ending closer than STOP_AT_BEND_AHEAD_CM (it runs out or turns away at a corner; on a
# straight the detector sees ~80 cm, replay of the 22:32 run: 55 -> 43 -> 36 -> 26 cm over the
# last 0.6 s before the corner), the visible tape curving tighter than STOP_AT_BEND_RADIUS_CM,
# or a corner sighted closer than STOP_AT_BEND_AHEAD_CM. Checked while following AND mid lane-change.
# 40 stops the nose ~20-25 cm short at 56 cm/s (run 22:45: trigger at 40 cm -> ~1.5 tiles short with
# the old 45). The nearest visible floor is 26 cm, so below ~30 there is no signal left.
# Corner handling does not start while this is on. 0: drive bends and corners as usual.
STOP_AT_BEND = 0
STOP_AT_BEND_AHEAD_CM = 40.0
STOP_AT_BEND_RADIUS_CM = 60.0
STOP_AT_BEND_FRAMES = 3
MOVE_DUTY_MIN_PCT = 80.0     # slowing for an obstacle, bend or lane change never goes below this duty (or below
                             # the page's Duty): 2026-12-08 the car stalled at 64% slowing for a box.
SLOW_FRACTION = 0.5          # an obstacle ahead: this fraction of BASE_DUTY_PCT
NOMINAL_SPEED_CMPS = 30.0    # NOT tied to the duty. It only turns the path's curvature into a wanted turn rate
                             # (rate = nominal speed * curvature) and paces the lane-change path in TIME.
                             # The car moves forward at the average of the two wheels, about 30 cm/s at 60% duty
                             # by the interim feed-forward fit in sketch.ino. If the car swings across the lane
                             # try a lower number (smaller turn rates asked for).
DUTY_MAX_PCT = 100.0         # a wheel's duty never goes above this; the PID's duty difference is limited to it too
DUTY_MIN_PCT = 25.0          # a wheel asked for less duty than this is sent as 0 (the motor would not turn)
# Per-wheel stiction floor (2026-12-05): a duty between 0 and this is raised to this before it is sent.
# The right motor on this PCB does not turn below ~55-60 %; the left is fine (0 = off).
RIGHT_DUTY_FLOOR_PCT = 55.0
LEFT_DUTY_FLOOR_PCT = 0.0
CHANGE_GAIN = 2.0            # a lane change asks for this many times pure pursuit's turn rate ...
CHANGE_MAX_OMEGA = 0.8       # ... up to this many rad/s
LANE_CHANGE_STANLEY = 1      # 1: follow the planned lane-change curve with Stanley steering (needs the gyro).
                             # 0: the old way, pure pursuit chasing the curve's sideways offset with CHANGE_GAIN.
STANLEY_GAIN = 1.0           # 1/s: how hard it pulls back onto the curve. Lower if it weaves.
STANLEY_SOFT_CMPS = 10.0     # added to the speed, so the correction stays gentle when slow
STEER_DELAY_S = 0.35         # how late the car answers a steering command (0.3-0.5 s in the 2026-12-08 18:19 runs).
                             # Stanley steers from where the car will be after this long. 0 = from where it is.
# The gyro and orientation. They are read by the microcontroller (sketch_r3/sketch_r3.ino) over I2C at 0x4A and sent up.
IMU_YAW_AXIS = "up"          # "up" = work out which way is up from the sensor's own orientation, so any mounting
                             # works (upside down, tilted). "x", "y" or "z" take that gyro axis as it is.
# Forward direction in sensor axes from this board’s IMU Drive nose-up calibration.
# Redone 2026-12-05 after the sensor board moved with the new ball caster (17 deg lift).
# Previous: (-0.94998916, -0.29987831, -0.08714127)
IMU_FORWARD_AXIS = (-0.96736694, -0.24938896, -0.04479223)
IMU_YAW_SIGN = 1.0           # multiplies the result: -1 flips it (only if the camera check says it is backwards)
IMU_MAX_AGE_S = 0.15         # a gyro reading older than this is not used (the camera takes over)
GYRO_FILTER = 0.5            # 0-1, weight of each new gyro sample in the turn rate
GYRO_SIGN_CHECK = 1          # 1: drop the gyro for the run if its turn rate keeps disagreeing in SIGN with the
                             # camera's while plainly following a confirmed lane (never during a lane change:
                             # the camera heading jumps as the line pair changes, which falsely tripped this on
                             # 2026-12-05 and left the car with no turn rate at all). 0: trust the gyro's sign.
IMU_BIAS_ALPHA = 0.02        # how fast the gyro's rest offset is learned (only while the wheels are stopped)
CAM_RATE_FILTER = 0.5        # 0-1, weight of each new camera turn-rate sample
CAM_RATE_MAX_GAP_S = 0.25    # two usable frames further apart than this do not make a rate
CAM_RATE_MAX_STEP = 0.25     # rad: a heading that jumps more than this in one frame is a bad reading
MERGE_SHARPNESS = 1.0        # how hard a lane change steers. The page's Merge slider sets this.
                             # During CHANGE_LANE it multiplies the pure-pursuit gain and divides
                             # LANE_CHANGE_RAMP_S, so 2.0 crosses about twice as fast, 0.5 half.
                             # MAX_OMEGA still caps the turn rate.
CAMERA_OBSTACLE_STALE_S = 0.5    # an obstacle list older than this counts as nothing seen
# Camera pose used ONLY for obstacle ranging: (focal_px, horizon_row, effective_lens_height_cm).
# Fitted 2026-11-19 from the box at 30/50/75/100 cm ahead in the car's lane and one
# lane (21.6 cm) to the right at 50 cm, all tape-measured from the lens; rms 1.2 cm. The
# focal length (56 deg HFOV) is near the nominal 62. The effective height is 5.3 cm although
# the lens is 10.2 cm up: the V floor in OBSTACLE_HSV_RANGES drops the shaded lower body, so
# the mask's bottom edge sits ~5 cm above the mat and the fit absorbs that. Re-fit if the
# colour ranges, the obstacle or the lighting change. The lane detector's own pose
# (CAMERA_HFOV_DEG, learned horizon ~103) read the same placements as 62/95/122/151 cm;
# it stays as it is because the steering and turn-test tuning depend on it.
# None = use the lane detector's pose instead.
# Refit 2026-11-29 from 7 points recorded with the page's Distance calibration panel (the object's
# floor-contact row against the tape-measured distance from the lens: row 239.5 = 21 cm, 226 = 25,
# 201.5 = 30, 174.5 = 40, 160 = 50, 141.5 = 75, 129.5 = 100). Height kept at the measured 10.16 cm;
# focal and horizon fitted: rms error 2.4%, worst point 4%. The camera tilt had changed since the
# fit below (horizon 110.6 -> 98.65), which read everything 30-70% too far. Nearest visible floor: 21.7 cm.
# Refit 2026-12-05 after the new ball caster tilted the camera up (lane horizon ~120 vs ~103): five
# in-lane placements read live from the detector's box bottom row, 12/16/20/30/40 in from under the
# lens = rows 214.5/195/183/161/150. Height 10.4 cm (measured 104 mm). Fitted focal and horizon:
# rms 4.3%, worst 7% at 100 cm (one image row there is ~5 cm). The old pose read 11-40% short.
# A box one lane to the right at 20 in sat 8 rows higher (175 vs 183): lens distortion or roll at
# the image edge, so edge readings run ~10% long. Not corrected.
# 2026-12-10: the camera has tilted since the 12-08 fit below (it read a 62 cm box as 41). Same values
# as FLOOR_POSE; on the 20:04 run, distance + wheel travel then stayed constant within 2 cm.
# Previous: (586.7, 107.8, 5.7)
OBSTACLE_POSE = (265.0, 89.4, 5.34)   # 2026-12-14: new camera attachment; horizon and height from the two yellow tapes of a live frame (vanishing row 89.4, width slope 3.57 px/row). Provisional until checked with a ruler. Was (265.0, 105.2, 3.40)   # 2026-12-13: box at 20 in -> foot row 125, 40 in -> row 115 (and run 165551 odometry agrees): K=f*h=1016, horizon 105. Was (265, 109.3, 5.54), which read ~2x far. Webcam was (694.0, 138.0, 4.6)
                                      # 33/50.8/76.2/101.6 cm (rows 209/174/151/141), rms 0.9 %. Implied HFOV ~31 deg.
# Obstacle horizon = the lane detector's learned horizon row + this. None = use the fixed row above.
# 2026-12-06: fitted from the box at 80 cm reading 83 with the lane horizon at 122 (fixed row 123.9).
# The lane horizon moved to 117.4 after a reboot and the fixed row then read 140 cm as 235.
# The camera's pose for placing TAPE on the floor (the tape map, white lines and bend memory):
# (focal_px at 320 wide, horizon row of 240, lens height cm). Fitted 2026-12-10 to a photo of blue strips at
# 12-40 in and the two lane tapes 7.5 in apart (calibration/floor_640x480.png). Roll -1.1 deg is not modelled.
# OBSTACLE_POSE now holds the same values. None = the old way
# (horizon and scale learned by the lane detector).
FLOOR_POSE = (265.0, 89.4, 5.34)   # 2026-12-14: new camera attachment, measured from the tapes of a live frame (see OBSTACLE_POSE). Was (265.0, 109.3, 5.54)   # 2026-12-12 IMX219 on the Pi 5: horizon and height from 139 yellow pairs of run 190521. Webcam was (694.0, 138.0, 4.6)
# 2026-12-10 23:40: the lane detector reads heading where the two lines cross its horizon row. It learned
# that row from line pairs only inside rows 67-125, but the measured horizon is row 138, so it sat at ~122:
# off centre the lines tilt unevenly and a wrong row turns offset into heading (0.008-0.011 rad per cm,
# always "pointing back in"). Lane following and merge settling then parked the car 5-10 cm off, a wheel
# on the line. Replays of the mat runs: two-line frames 1821 -> 2017, >5 cm jumps 295 -> 206. 0 = learn it.
LANE_HORIZON_FIXED_FRAC = FLOOR_POSE[1] / 240.0
if LANE_HORIZON_FIXED_FRAC:
    LANE_HORIZON_FRAC = LANE_HORIZON_FIXED_FRAC
# 2026-12-10 23:40 (user: after every merge the wheel on the side it came from rides on the yellow).
MERGE_CENTRE_CM = 1.5            # a change into a lane's middle settles until this close (camera and pose; 0 = old
                                 # LANE_CHANGE_DONE_CM / _CAMERA_CM). The car has ~1.3 cm spare each side.
MERGE_SETTLE_MAX_CM = 90.0       # ... but hands over to lane following after this far settling anyway (a bend)
MERGE_SETTLE_STANLEY_GAIN = 1.5  # settling pulls in this hard (STANLEY_GAIN for the curve itself). Simulated, 0.35 s
                                 # late: 8 cm off -> within 1.5 cm in ~67 cm, no overshoot; 2.0 overshot at 0.5 s late
MERGE_SETTLE_CAMERA_FULL = 1     # settling, a reading with both lines sets the position outright (was half weight)
MERGE_LATE_SHIFT_ONE_LINE = 1    # 2026-12-10 23:50: past half a lane in a crossing, one-line readings also correct the position
                                 # (was two-line only; left merges still left the curve 5-7 cm short). 0 = two lines only.
MERGE_LATE_ONE_LINE_GATE_CM = 8.0  # ... if within this of the pose two frames running (a wrong boundary is ~19 cm off)
MERGE_SHIFT_FULL_LANE = 1        # 2026-12-10 23:55: a lane change's curve moves exactly one lane width (LANE_WIDTH_CM), not the
                                 # camera's distance to the next lane's middle (median 17 cm on the mat: curves ended short)
MERGE_FOLLOW_AT_CURVE_END = 1    # 2026-12-10 (user): a lane change ends, and lane following starts, as soon as its curve has
                                 # brought the car round into the new lane: no settling to MERGE_CENTRE_CM. 0 = settle first.
MERGE_PURSUIT = 1                # 2026-12-10 (user): a lane change steers by pure pursuit at a point on the new lane's middle,
                                 # MERGE_PURSUIT_LOOKAHEAD_CM ahead of the camera, from the remembered (wheel + gyro + camera)
                                 # position, instead of following the planned S-curve. 0 = the S-curve (Stanley) as before.
MERGE_PURSUIT_LOOKAHEAD_CM = 12.0   # simulated with the measured 0.4 s steering lag: 10 crosses fastest (2 cm off at ~41 cm),
                                    # 15 is calmer (~47 cm); under 10 it sits at full lock and overshoots
MERGE_PURSUIT_DONE_CM = 3.0      # the change is done (lane following starts) within this of the new middle ... (2.0 at 00:01)
MERGE_PURSUIT_DONE_HEADING = 0.20   # ... once the car has turned back to within this of straight (rad, ~11 deg; 0.10 at 00:01:
                                    # the 00:02 runs crept in at 0.15 rad and never counted as done)
OBSTACLE_HORIZON_OFFSET = None   # None = range from the fitted row in OBSTACLE_POSE. 2026-12-08: the tracked-line detector's learned
                                 # horizon wandered 99-110 with the car parked (fit noise, not pitch), so following it moved a 98 cm
                                 # box between 77 and 98. A slow median of the learned horizon would be the way to track real pitch drift.
# Previous: OBSTACLE_POSE = (308.0, 98.65, 10.16)
# Previous fit, kept for reference:
# OBSTACLE_POSE = (321.3, 110.6, 10.16)  # 2026-11-22 evening: height back to the real 4 in. The 5.3
                             # fit absorbed the old V>=190 mask cutting the bottom ~5 cm off the box;
                             # with the full box masked that read half the true distance (38 cm for
                             # a row the lane geometry puts at 69 cm). Re-fit focal/horizon if the
                             # tape measure disagrees by more than ~5 cm at 100 cm.
                             # Fit 2026-11-22 to two tape-measured placements, 32.5 in (82.6 cm, blob
                             # bottom row 150) and 60 in (152.4 cm, row 132). Beyond ~120 cm one image
                             # row is ~10 cm, so expect +/-10 cm there.
# Top-down view on the web page (birdseye.py). Only drawn while the page shows it.
BIRDSEYE_RANGE_CM = 120       # how far ahead of the camera it shows
BIRDSEYE_HALF_WIDTH_CM = 45 # how far to each side
BIRDSEYE_PX_PER_CM = 2.5
# The car as drawn on the top-down view and tape map, seen from above (z = 0 is the camera). Sizes from the
# 3D model (full_car.py, 2026-12-08); its wheels are placeholders, so tape-measure the width across the tyres.
CAMERA_TO_REAR_AXLE_CM = 19.4   # lane changes, corner turn point and tape map: camera ahead of the rear axle. Measured 2026-12-08 (7.65 in).
CAR_LENGTH_CM = 17.78          # obstacle passing and the maps (unchanged)
CAR_WIDTH_CM = 10.16           # obstacle passing and the maps (unchanged)
CAR_WHEEL_DIAMETER_CM = 6.06   # implied by the 2026-12-08 tape check (was 6.35, 2.5 in)
CAR_WHEEL_WIDTH_CM = 2.54      # 1 in
CAR_BOX_WIDTH_CM = 14.1        # the rest are only for the drawing: the electronics box,
CAR_CHASSIS_WIDTH_CM = 8.9     # the plates between the wheels,
CAR_FRONT_TRACK_CM = 13.7      # front tyre centre to centre,
CAR_REAR_TRACK_CM = 12.7       # rear tyre centre to centre (the differential uses TRACK_CM)

# --- Web remote (MODE = "web") ---
# Open http://10.194.91.71:8080 on a computer on the same network.
CAR_IP = "10.194.91.71"      # the Uno Q's address; the server still listens on every interface
WEB_PORT = 8080
WEB_MAX_SPEED = 75           # cm/s, each wheel, manual driving (100% duty in the air; less on the floor)
# Manual Left/Right (see web.py speeds): tank steer — one wheel forward, one reverse.
WEB_HEARTBEAT_S = 3.0        # self-driving modes stop if the page is gone this long

# --- Lidar (STL19P / LD19) ---
LIDAR_PORT = "/dev/serial0"
LIDAR_BAUD = 230400
LIDAR_MIN_RANGE_CM = 3.0
LIDAR_MAX_RANGE_CM = 350.0
LIDAR_MIN_INTENSITY = 20
LIDAR_MOUNT = None  # surveyed (right_cm, forward_cm from camera, clockwise yaw_deg)
                   # None shows sensor coordinates without feeding the driving planner.

# --- Wheel speed controller ---
# Lives entirely in sketch_r3/sketch_r3.ino (KF_LEFT/KF_RIGHT feed-forward from the
# duty-cycle benchmark, PWM_OFFSET_* breakaway, KP_SPEED/KI_SPEED/I_LIMIT, and
# KP_STRAIGHT_HOLD). Python only sends target wheel speeds, so there is nothing
# to set here. Re-run the duty-cycle test and edit the sketch if the battery,
# the driver, or CM_PER_TICK changes.

# --- Loop ---
LOOP_HZ = 20

# ---------- Gyro trim on the steering angle (ackermann.GyroTrim) ----------
GYRO_TRIM = 1                      # 0 = steer by geometry alone
GYRO_TRIM_KP = 4.0                 # degrees per rad/s of yaw-rate error. First guesses, not tuned on the floor
GYRO_TRIM_KI = 3.0                 # degrees per rad
GYRO_TRIM_KD = 0.0
GYRO_TRIM_MAX_DEG = 5.0            # the correction never exceeds this
GYRO_TRIM_MIN_SPEED_CMPS = 8.0     # off below this speed

# 2D lane model (lane_model.py): drawn in the page's track view (bottom right); it does not steer.
LANE_MODEL_SHOW = 1
LANE_MODEL_ON_CAMERA = 0         # 1 also draws it over the camera video
LANE_MODEL_HORIZON_ROW = 128.0   # horizon row of a 240-high frame, fitted to the tape on the 2026-12-08 evening drives
