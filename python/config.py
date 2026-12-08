# All tunable numbers in one place.
# The microcontroller pins are in sketch/pins.h.

# --- What to run ---
# Modes are picked and started on the web page (http://10.194.91.71:8080).
# This only chooses which one is selected when the program starts.
# "web" (manual driving) also starts running right away; the others wait
# for the Run button.
# "drive" | "web" | "heading_align" | "straight_test" | "duty_test" | "lidar_test"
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
CM_PER_TICK = 0.0935          # wheel circumference / encoder ticks per revolution.
                             # Calibrated 2026-11-19 from two tape-measured straight runs.
                             # Speeds before that date were really 1.9x what the numbers said.

# --- Speeds (cm/s) ---
# The page's speed slider sets these while a run is going.
# SLOW_SPEED stays half of CRUISE_SPEED.
CRUISE_SPEED = 30             # cm/s
SLOW_SPEED = 15
# Speed slider at 0 = OBSERVE: lane following runs completely (camera, planner,
# pose, pure pursuit, overlays) as if driving at this speed, but the wheels are
# sent 0, so the car stays put. Push it by hand and watch where it aims.
OBSERVE_SPEED = 30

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
HEADING_RATE_FILTER = 0.4    # 0-1, how much each new heading-rate sample counts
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
DRIVE_END_LOST_S = 2.5       # no lane this long while following -> the run is over (end of the tape, or picked up)
DRIVE_RESEEN_FRAMES = 3      # after the lane was gone > LANE_LOST_TIMEOUT_S, it must hold this many frames to count again
DRIVE_RAMP_S = 1.5           # reach cruise speed over this long after GO, so the caster lines up at low speed
DRIVE_RAMP_START = 0.4       # fraction of cruise speed at the first instant of the ramp
RECORD_DRIVE = True          # save camera frames + a CSV of each lane-following run in runs/
RECORD_MAX_FRAMES = 3000     # about 100 s at 30 fps, roughly 30 MB
# --- Heading align (modes.py: spin until the nose matches the lane) ---
# heading > 0 means the car points right of the lane; spin left until ~0.
HEADING_ALIGN_KP = 120       # cm/s of wheel spin per rad of heading error
HEADING_ALIGN_MAX_SPEED = 25  # cm/s each wheel, hardest spin
HEADING_ALIGN_DONE = 0.06    # rad (~3.5 deg). Closer than this = facing the lines
HEADING_ALIGN_SETTLE_S = 0.5 # must stay inside DONE this long before stopping
HEADING_ALIGN_FILTER = 0.35  # 0-1, how much each new camera heading counts
HEADING_ALIGN_LOST_S = 1.0   # no lane this long while spinning -> stop
# --- Turn test (turntest.py: effective wheel base and turn response) ---
# Spins are whole turns by encoder count; the camera's residual heading when
# the lane comes back into view says how far off WHEEL_BASE_CM is. Breakaway
# slip is a fixed few cm per wheel, so whole turns make it negligible.
TURN_TEST_SPIN_TURNS = 1     # full rotations per spin sample (1 keeps the lane in view afterward)
TURN_TEST_SPIN_REPEATS = 0   # right+left pairs of spins (0 = arcs only; wheel base is already measured)
TURN_TEST_SPIN_SPEED = 10    # cm/s each wheel while spinning in place
# Arcs run for a fixed time, gently, so the camera heading stays under its
# clamp (~29 deg): 0.20 rad/s x 2 s = 23 deg.
TURN_TEST_ARC_REPEATS = 2    # right+left pairs of arcs (4 arcs ~ 160 cm of track)
TURN_TEST_ARC_S = 2.0        # seconds per arc
TURN_TEST_ARC_SPEED = 20     # cm/s forward during the arcs
TURN_TEST_ARC_OMEGA = 0.20   # rad/s commanded turn rate during the arcs
# --- Obstacle distances (cm) ---
STOP_DISTANCE_CM = 30         # something this close ahead -> STOP
SLOW_DISTANCE_CM = 80         # something this close ahead -> drive slower
SIDE_CLEAR_DISTANCE_CM = 100   # side must be clear this far to change lanes
# The course, left to right, one letter per tape: R = the first tape colour (LEFT_LINE_HSV_RANGES,
# "red" inside the code), Y = the second (RIGHT_LINE_HSV_RANGES, "yellow"). The original course was
# "RYYR" (red | yellow | yellow | red, three lanes). 2026-12-06: a two-lane course on the tile floor,
# GREEN | PINK | PINK: pink is the first colour (its hue sits where red was), green the second.
COURSE_TAPES = "YRR"         # 2026-12-08 hallway course: NEON | PINK | PINK = two lanes (user confirmed)
# How each tape channel is shown: display name, page colour (CSS), overlay colour (BGR).
# "red" is the first colour channel (LEFT_LINE_HSV_RANGES), "yellow" the second.
TAPE_DISPLAY = {"red": ("pink", "#ff8fd0", (210, 150, 255)),
                "yellow": ("neon", "#c6ff3a", (60, 255, 200))}
LANE_COUNT = len(COURSE_TAPES) - 1   # marked lanes on the course
LANE_TAPE_COLORS = tuple("red" if c == "R" else "yellow" for c in COURSE_TAPES)   # code names per tape, left to right (controller, lanepath)
START_LANE = 1               # the car starts here (0 = leftmost). 2026-12-08: the pink|pink lane.
LANE_CHANGE_TIMEOUT_S = 8.0  # stop if a lane change has not finished by then (was 4; too short at these speeds)
LANE_CHANGE_RAMP_S = 0.6     # the target slides over to the next lane over this long. 1.0 crossed at ~20 deg in
                             # 4 s / 100 cm of track; 0.6 aims for ~25-30 deg, the most the camera reads cleanly.
LANE_CHANGE_SPEED_FRAC = 1.0 # lane changes run at this fraction of cruise. Pure pursuit's turn rate scales
                             # with speed, so at half speed the car only crabbed ~3 cm/s and timed out.
LANE_CHANGE_SETTLE_S = 0.2   # stay centered and nearly straight for this long
LANE_CHANGE_MAX_PATH_HEADING = 0.45   # maximum planned heading across the lane, radians
LANE_CHANGE_DONE_YAW_RATE = 0.15      # rad/s; finish only after rotation settles
LANE_JUMP_FRAMES = 2         # frames in a row the centre must read as the new pair before 'settle' starts
LANE_CHANGE_DONE_CM = 5.08 # centered: offset smaller than this
LANE_CHANGE_DONE_CAMERA_CM = 6.35  # and, when the camera has a confirmed lane, it must see the destination lane with an offset under this
LANE_CHANGE_DONE_HEADING = 0.20  # and heading smaller than this (radians, ~11 deg)
# Last-resort stop inside the motor loop, closer than STOP_DISTANCE_CM.
# Keep this equal to STOP_DISTANCE_CM in sketch/sketch.ino. The VL53L1X and the lidar both use it.
ESTOP_DISTANCE_CM = 15
# Which modes the emergency stop applies to, and how long the wheels keep
# running with no command, are decided in sketch/sketch.ino (wantEstop,
# CMD_TIMEOUT_MS, WEB_TIMEOUT_MS). Bench tests leave the lidar staring at a
# wall, so the stop is off for those; "web" blocks forward itself instead.

# --- Microcontroller link ---
LINK = "serial"              # "serial" = Raspberry Pi + Uno R3 over USB (sketch_r3), "bridge" = Uno Q (sketch)
SERIAL_PORT = None           # None = first /dev/ttyACM* or /dev/ttyUSB*; or e.g. "/dev/ttyACM0"
SERIAL_BAUD = 115200         # must match SERIAL_BAUD in sketch_r3/sketch_r3.ino

# --- IMU (BNO085) ---
IMU_SOURCE = "pi"            # "pi" = on the Pi's I2C (python/imu.py), "mcu" = read by the sketch, "off"
IMU_I2C_BUS = 3              # /dev/i2c-3 = software I2C from dtoverlay=i2c-gpio (pi/README.md)
IMU_ADDRESS = 0x4A
IMU_RATE_HZ = 50             # how often the Pi polls the sensor
IMU_MAX_FAILURES = 50        # consecutive read errors before the sensor is reopened

# --- Camera ---
CAMERA_SOURCE = "usb"        # "usb" = USB webcam (HBV-W202012HD on the Pi), "csi" = UNO Media Carrier camera via libcamera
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
# Automatic white balance on every frame. Removes the CSI camera's purple
# cast so the HSV ranges below see the tape's real colors.
CAMERA_WHITE_BALANCE = True  # the USB webcam has its own AWB; turn this off if the tape colors drift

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
LEFT_LINE_HSV_RANGES = [((138, 28, 165), (168, 255, 255))]   # first colour: pink tape as the HBV USB camera on the Pi
                             # renders it (2026-12-08, hallway frame): H 138-162, S 32-57, V 194-255. The Uno Q camera put
                             # the same pink at H 0-24. The grey floor sits at H ~112, S ~44, V ~206, so hue is the separator.
RIGHT_LINE_HSV_RANGES = [((40, 40, 90), (95, 255, 255))]         # second colour: neon yellow (was yellow, then green). A
                             # gate only: with LANE_SECOND_FROM_REL the pixel must also stand out from the
                             # local floor in Lab (the tile floor itself is H ~88, S ~32 at times)
LANE_SECOND_FROM_REL = True  # second colour = HSV gate AND local-contrast mask (not OR)
# The red | yellow course, for reference:
# LEFT_LINE_HSV_RANGES = [((0, 50, 80), (19, 255, 255)), ((165, 50, 80), (179, 255, 255))]   # red
# RIGHT_LINE_HSV_RANGES = [((26, 50, 100), (45, 255, 255))]                                 # yellow
# A solid patch of tape colour is not tape (2026-12-05: the orange box 25 cm away was read as a red
# line on the right and the car steered into it; its hue 0-22 is inside the red range). A connected
# blob at least this wide AND this tall in the lane ROI, filling at least this fraction of its box,
# is erased from the colour mask before lines are fitted. Tape is a thin strip: narrow, or sparse
# in its bounding box when it runs diagonally.
LANE_SOLID_MIN_W_PX = 40
LANE_SOLID_MIN_H_PX = 25
LANE_SOLID_MIN_FILL = 0.45
# Second way to find the tape, for dim or washed-out light where the fixed
# ranges above miss it: tape whose colour differs enough from the floor next to
# it (Lab units, floor noise is about 2-3). Used together with the ranges above.
LANE_RELATIVE_COLOR = True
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
LANE_USE_NET = True          # True: lane_net.py finds the tape with the trained network (lane_net.onnx, teammate's
                             # session, 2026-12-08); False: the HSV ranges above. On the car 2026-12-08 04:30: the net's masks are solid
                             # where the HSV masks fragment, same lines found, 53 ms/frame on the Pi 4 (vision ~13-14 fps).
LANE_NET_YELLOW_HUES = (40, 95)   # lane_net.py: tape pixels with this hue are the second (neon yellow-green) colour;
                                  # everything else the network marks as tape is the first (pink). Same hues as RIGHT_LINE_HSV_RANGES.
LANE_ROI_TOP = 0.48          # ignore the top 48% of the image (above the road)
LANE_MAX_WIDTH_FRAC = 2.5    # widest first pair accepted (fraction of image width): the webcam sits low,
                             # so one lane is wider than the picture on the bottom row
LANE_TRACKED_LINES = True    # find lines as straight runs of tape (for the low webcam); False = row bands
LANE_TAPE_MIN_ROWS = 12      # a line needs this many image rows of tape
LANE_TAPE_MAX_WIDTH_PX = 45  # a run wider than this in one row is not tape
LANE_TAPE_TOL_PX = 3.0       # how far a run's middle may sit from a line and belong to it
LANE_TAPE_MAX_GAP_ROWS = 8   # a bigger break than this ends a line
LANE_TAPE_MAX_LINES = 3      # most lines looked for per colour
LANE_TAPE_TRIES = 150        # random line guesses per search
LANE_BANDS = 8               # row bands used to fit each line
LANE_FIT_BREAK_FRAC = 0.10   # the straight fit of a tape stops at the first sample that leaves the line
                             # through the nearer ones by more than this fraction of the lane width at
                             # that row (a corner or kink ahead; the rest still feeds bend/corner/tape-end)
LANE_FIT_BREAK_MIN_PX = 4.0  # ... and never less than this many pixels (band-median noise)
LANE_MIN_PIXELS = 60         # fewer matching pixels than this = line not seen
LANE_LINK_MAX_SLOPE_SWING = 0.5  # px of x per px of y (~27 deg). A band point that would bend a
                             # track's direction by more than this starts a new track instead.
                             # Stops a leaning near tape being stitched to the far tape (2026-11-22).
LANE_LINK_MAX_BAND_SKIP = 2  # a track that has missed this many bands is finished; points above
                             # it start a new track rather than extending it across the gap
LANE_RELEARN_FRAMES = 12      # lines in view that the floor model cannot place for this many frames in a row: forget the
                             # learned lane width and horizon and learn them again (the car was lifted and put down).
                             # Was 30, which at the 12-14 fps the vision loop ran at meant over 2 s.
LANE_FORGET_S = 1.0           # no lane lines at all for this long (the car was lifted): forget the learned lane
                             # width and horizon, so the first good frame after it is put down relearns them.
LANE_MIN_BAND_PIXELS = 4
LANE_DEFAULT_WIDTH_FRAC = 1.4   # lane width guess (fraction of image width) before both lines seen
LANE_MIN_WIDTH_FRAC = 0.4       # narrower than this = bad detection, don't learn it (a real lane is ~0.7-0.9 here)
LANE_HORIZON_FRAC = 0.43     # horizon row guess (fraction of image height); learned once both lines are seen
LANE_HORIZON_MIN_FRAC = 0.28 # only learn a horizon inside this band of the image height. A wrong
LANE_HORIZON_MAX_FRAC = 0.52 # pair mid lane-change once taught row 52 of 240 (true ~105) and the
                             # floor fit then rejected the real pair until the next Run (2026-11-22).
CAMERA_HFOV_DEG = 31         # HBV-W202012HD USB camera on the Pi: 2026-12-08 distance fit gave focal 586.7 px for 320 px -> 31 deg (the old CSI/C920 setups were ~62)
SHOW_LANES = True            # draw the detected lines on the camera video

# --- Orange obstacles (obstacle_detector.py) ---
# Color segmentation: orange pixels -> blobs -> floor distance from the blob's
# bottom edge (same camera pose the lane detector learns from the tape).
# Measured 2026-11-19 on RAW frames (/raw.jpg; the video stream tints the
# tape pixels red, so never tune from it): the orange print is overexposed,
# H 1-19, S 66-106, V ~243. The red tape is H 11-19, S 50-73, V 131-167.
# Hue cannot tell them apart and saturation barely can; brightness does, so
# the V floor is what keeps the tape out. The shape filters below are the
# second line of defence: tape is a long thin diagonal, the print is compact.
# Check the "Obstacle mask" preview on the web page if the tape lights up.
# Re-measured 2026-11-22 under the evening lights: the box is no longer
# overexposed and reads H 2-5, S 73-87, V 118-166; the red tape H 1-5,
# S 65-79, V 130-140. Colour cannot tell them apart any more, so the V
# floor is down to 110 (catches the box, and the tape) and the tape is
# removed by geometry instead: obstacle_detector blanks a corridor along
# every red line the lane detector fitted (OBSTACLE_TAPE_ERASE_PX) before
# looking for blobs, and a blob narrower than OBSTACLE_MIN_WIDTH_PX is
# never an obstacle.
OBSTACLE_HSV_RANGES = [((0, 55, 110), (22, 255, 255)),
                       ((165, 55, 110), (179, 255, 255))]
OBSTACLE_TAPE_ERASE_PX = 14  # half-width of the corridor blanked along each fitted red line (bottom row;
                             # it narrows toward the horizon with the lane width)
OBSTACLE_MIN_WIDTH_PX = 10   # blobs thinner than this are tape or noise, not a printed obstacle
OBSTACLE_ROI_TOP = 0.30      # ignore the top 30% of the image (tall objects still reach below it)
OBSTACLE_MIN_AREA_FRAC = 0.002   # blobs smaller than 0.2% of the frame are noise
OBSTACLE_MAX_ASPECT = 2.5    # wider than 2.5x its height = a streak on the floor, not an object
OBSTACLE_MIN_FILL = 0.30     # blob must fill this much of its bounding box (a diagonal tape line fills ~0.1)
OBSTACLE_BOTTOM_WIDTH_FRAC = 0.6   # floor-contact row = lowest row still this wide (cuts the reflection tail under a box)
OBSTACLE_MAX_RANGE_CM = 250   # blobs that map farther than this on the floor are dropped
SHOW_OBSTACLES = True        # draw obstacle boxes on the camera video

# --- Avoiding camera obstacles (planner.py) ---
# The nearest orange obstacle in each lane feeds the planner. One in this
# lane counts like anything ahead (SLOW_DISTANCE / STOP_DISTANCE above) and,
# with AUTO_AVOID, starts a lane change to a free neighbour. The planner
# remembers the lane it left and merges back once the odometer says the
# car is past where the obstacle was.
AUTO_AVOID = True            # change lanes on our own around an obstacle in this lane
AVOID_DISTANCE_CM = 100      # start the lane change when the obstacle is this close ahead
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
AVOID_TURN_MARGIN_CM = 4.0   # finish the shift this much earlier still (reaction delay, wheel scrub)
AVOID_SPARE_CM = 4.0         # aim this much past the clearance when the box reaches into the next lane.
                             # 1.5 until 2026-12-05: a 12.6 cm box 1 cm right of centre needed a 19 cm shift and
                             # the car had 16 with 16 deg of yaw when the touch check stopped it alongside the box.
AVOID_TOUCH_CM = -1.5        # during the sharp pass, stop only if the car gets this close to the box.
                             # Negative = tolerate that much modelled overlap: the footprint's rear corner is a
                             # sharp rectangle and the pose is only good to a few cm (was 0.5).
AVOID_TURN_PUSH_PCT_PER_S = 90.0  # extra duty per second while a one-wheel turn is not getting going
AVOID_TURN_DONE_RAD = 0.08   # the turn back is finished when the heading is this close to the lane
AVOID_PREFER_SIDE = "right"  # from the middle lane, pass on this side unless the box clearly sits on
                             # it (its position is more than AVOID_SIDE_MARGIN from the lane centre)
AVOID_SIDE_MARGIN = 0.20     # lane widths. Below this the box counts as centred and the preference wins
AVOID_RETURN_DWELL_S = 1.0   # stay centred in the new lane at least this long before merging back
AVOID_RETURN_RELAXED_S = 2.5 # waited this long past the return point with the offset small but the heading
                             # never under AVOID_RETURN_HEADING (the red|yellow pair reads a steady
                             # 0.1-0.17 rad bias): merge back anyway
AVOID_RETURN_CENTRED_CM = 2.54  # centred: offset smaller than this ...
AVOID_RETURN_MIN_TAPE_CM = 60  # no merge back while the fitted tape ends closer than this (reach is ~80 cm)
LANE_CHANGE_BLIND_S = 1.0    # a lane change with no tape seen at all for this long stops (left the course)
AVOID_RETURN_HEADING = 0.10  # ... and heading smaller than this (rad) for the whole dwell
LANE_CHANGE_PATH = True      # follow a planned S-curve (lanepath.py) instead of sliding the target
                             # over LANE_CHANGE_RAMP_S. The curve is laid along the odometer when the
                             # change starts and translated when the camera locks the new lane.
LANE_CHANGE_LENGTH_CM = 80  # track length of the S-curve at Merge 1.0x (odometer cm). Merge 2.0x
                             # halves it. With the path on, the Merge slider only sets this length.
PLAN_SHOW = True             # draw the followed path and the lookahead point on the video and top-down view
PLAN_RANGE_CM = 100          # how far ahead the path is drawn (true cm)
MERGE_SLOWDOWN = 0.0         # how much a sharper merge also slows down: speed during the change is
                             # cruise / Merge**MERGE_SLOWDOWN (never below SLOW_SPEED). 1.0 means
                             # Merge 2.0x crosses in half the track at half the speed, so the turn
                             # rate the wheels need stays about the same and MAX_OMEGA is not hit.
                             # 0 keeps cruise speed through the change (old behaviour).
# --- Turn-rate control (controller.py, turnrate.py) ---
# The path planning only decides a wanted TURN RATE (rad/s). An inner loop adjusts the two wheels'
# duty cycles with a PID until the turn rate the car is really making equals it. The real turn
# rate is the BNO085 gyro (the camera's turn rate is the backup and a cross-check). There is no map
# from a duty cycle to a linear speed or to a turn rate: the wheels sit either side of BASE_DUTY_PCT
# and the PID widens the difference between them (left = base - D/2, right = base + D/2) until the
# measured turn rate matches.
#   D (right duty - left duty) = TURN_KP * error + integral of TURN_KI * error + TURN_KD * d(error)/dt
#   error = wanted turn rate - measured turn rate   (+ = turning left, rad/s)
# --- 90 degree corners (corner.py) ---
CORNER_TURN = 1              # see a corner ahead, then drive it from memory on the gyro and encoders
CORNER_ANGLE_DEG = 90.0      # how far to rotate
CORNER_ANGLE_FROM_SIGHT = True   # rotate by the bend angle measured when the corner was sighted (2026-12-08)
CORNER_ANGLE_MIN_DEG = 30.0      # ... clamped to this range; CORNER_ANGLE_DEG is used when no angle was measured
CORNER_ANGLE_MAX_DEG = 120.0
# CORNER_RADIUS_CM (the turn point sits this far before the new lane's centreline) is derived below
# from the wheel geometry: see after CORNER_MAX_REVERSE_PCT.
CORNER_CAMERA_TO_AXLE_CM = 0.0   # camera to drive axle, along the car. 2026-12-05: the lens sits directly above the axle (was an 8 cm guess)
CAMERA_LATERAL_OFFSET_CM = 0.0   # lens sideways from the car's centreline, + = lens to the RIGHT of it. The
                                 # detector measures everything from the lens; this shifts offsets and the
                                 # floor fit to the car's centre. CALIBRATE: put the car centred in a lane by
                                 # ruler (same distance from each tape to the same point on each side of the
                                 # car), read "car X cm right of centre" on the bird's-eye, and set this to X.
                                 # 2026-12-06: after merges the car sat ~2.5 cm right while the camera read ~1.
CORNER_DUTY_PCT = 80.0       # duty during the whole corner (never above the page's Duty). 45 until 2026-12-06:
                             # under the ~70 % torque floor the approach crawled, yawed 50 deg on the caster and
                             # never reached the turn point
CORNER_RATE = 0.9            # rad/s wanted while rotating
CORNER_MIN_RATE = 0.4        # rad/s wanted just before the end
CORNER_TAPER_GAIN = 2.0      # rad/s wanted per rad still to turn
CORNER_YAW_ACCEL = 1.8       # rad/s² when building turn rate from the approach
CORNER_FF = 80.0             # duty % of wheel difference per rad/s wanted, before feedback
# Where the car's centre goes while it rotates. The rotation holds the outside wheel at the corner duty
# and takes the inside wheel down, to reverse at most CORNER_MAX_REVERSE_PCT. With the inside wheel
# stopped the car pivots about that wheel and its centre travels a quarter circle of half a wheelbase;
# with the inside wheel fully reversed it spins about its centre (radius 0). The turn point has to
# start that far before the new lane's centreline (corner._to_turn_from). 2026-12-07: this was a fixed
# 18 cm meant for an arc the car never drives, which put the car ~11 cm toward the inside of every
# corner (lane 0 -> lane 1 on a right turn).
def _pivot_radius_cm():
    outer = CORNER_DUTY_PCT
    r = max(0.0, min(1.0, CORNER_MAX_REVERSE_PCT / outer)) if outer > 0 else 0.0
    return 0.5 * WHEEL_BASE_CM * (1.0 - r) / (1.0 + r)
CORNER_MAX_REVERSE_PCT = 0.0     # the inside wheel may reverse up to this. 0 since 2026-12-05: the PCB's
                                 # right motor cannot reverse (pin 9 -> BIN1 open) and the test corner turns
                                 # right, so the plan must not count on it. Was 45.
CORNER_RADIUS_CM = _pivot_radius_cm()   # 7.0 cm with no reverse (WHEEL_BASE_CM 13.97)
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
CORNER_ARM_CM = 45.0         # remember a corner once it is this close
CORNER_REFINE_MIN_CM = 26.0  # closer sightings than this no longer move the turn point
CORNER_FIT_CM = 9.0          # length of straight tape used as the reference line
CORNER_NEAR_GAP_CM = 8.0     # tape must start within this of the nearest visible floor
CORNER_ONSET_CM = 2.5        # sideways departure that marks the start of the bend
CORNER_MIN_DEV_CM = 7.0      # the tape must depart at least this far ...
CORNER_MIN_ANGLE_DEG = 33.0  # ... and run off at least this steeply
CORNER_MIN_PIXELS = 60       # smallest piece of tape considered
# Second way to sight a corner (2026-12-05): the fitted tape simply ends ahead. The corner finder
# above missed the test corner (the mask splits at the kink) while the tape extent fell 80 -> 55 ->
# 44 -> 36 cm. When no proper sighting exists and the tape ends within CORNER_TAPE_END_CM, a sighting
# is made at that distance in CORNER_TAPE_END_DIRECTION (+1 right, -1 left: the course's corner).
# 0 turns this off.
CORNER_TAPE_END_CM = 45.0
CORNER_TAPE_END_DIRECTION = 0    # 2026-12-06: 0 = take the direction from the tape (kink side, or which
                                 # tape ends first) and make no sighting when neither says; was 1 (always right)
CORNER_INSIDE_SHORTER_CM = 8.0   # the inside tape has to end this much nearer than the outside one to count
LANE_EDGE_MARGIN_PX = 14         # a tape whose farthest sample is this close to the frame's side has left the
                                 # picture, not ended: no reach for the corner cues
CORNER_TAPE_END_MIN_CM = 18.0    # a corner sighting closer than this is not one (the view starts ~20 cm out)
CORNER_SIGHT_HEADING_TOL = 0.3   # a sighting whose heading estimate differs from the lane's by more (rad) is dropped
CORNER_CONFIRM_FRAMES = 4    # sightings that must agree ...
CORNER_MISS_FRAMES = 3       # ... with no longer gap than this between them
CORNER_MATCH_CM = 9.0        # how far a sighting may differ from the expected distance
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
BEND_FEEDFORWARD = 0.6       # lane following steers into a visible bend ahead: this fraction of speed * curvature (0 = off)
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
SLOW_FRACTION = 0.5          # an obstacle ahead: this fraction of BASE_DUTY_PCT
NOMINAL_SPEED_CMPS = 30.0    # NOT tied to the duty. It only turns the path's curvature into a wanted turn rate
                             # (rate = nominal speed * curvature) and paces the lane-change path in TIME.
                             # The car moves forward at the average of the two wheels, about 30 cm/s at 60% duty
                             # by the interim feed-forward fit in sketch.ino. If the car swings across the lane
                             # try a lower number (smaller turn rates asked for).
TURN_KP = 50.0               # duty % per rad/s of turn-rate error. First guesses, not tuned on the floor
TURN_KI = 40.0               # duty % per rad of accumulated turn error
TURN_KD = 0.0                # duty % per rad/s^2 of error rate (0 = off)
TURN_I_MAX = 60.0            # duty %: the integral part never adds more than this
DUTY_MAX_PCT = 100.0         # a wheel's duty never goes above this; the PID's duty difference is limited to it too
TURN_SIGN_DEADBAND = 0.05    # rad/s: a wanted turn smaller than this does not count as a direction (integral reset on a flip)
DUTY_MIN_PCT = 25.0          # a wheel asked for less duty than this is sent as 0 (the motor would not turn)
# Per-wheel stiction floor (2026-12-05): a duty between 0 and this is raised to this before it is sent.
# The right motor on this PCB does not turn below ~55-60 %; the left is fine (0 = off).
RIGHT_DUTY_FLOOR_PCT = 55.0
LEFT_DUTY_FLOOR_PCT = 0.0
CHANGE_GAIN = 7.0            # a lane change asks for this many times pure pursuit's turn rate ...
CHANGE_MAX_OMEGA = 1.0       # ... up to this many rad/s
# The gyro and orientation. They are read by the microcontroller (sketch/sketch.ino) over I2C at 0x4A and sent up.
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
OBSTACLE_POSE = (586.7, 107.8, 5.7)   # 2026-12-08 HBV USB camera on the new chassis, lens 5.7 cm up: fitted to the orange box at
                                      # 33/50.8/76.2/101.6 cm (rows 209/174/151/141), rms 0.9 %. Implied HFOV ~31 deg.
# Obstacle horizon = the lane detector's learned horizon row + this. None = use the fixed row above.
# 2026-12-06: fitted from the box at 80 cm reading 83 with the lane horizon at 122 (fixed row 123.9).
# The lane horizon moved to 117.4 after a reboot and the fixed row then read 140 cm as 235.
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
# The car as drawn on the 2D view, seen from above, front at the top (z = 0 is the camera). Only a drawing.
# Body 7 in long x 4 in wide with two big wheels on its sides at the front, each 2.5 in across (the
# diameter, along the car) and 1 in wide. The wheel centres are WHEEL_BASE_CM apart (tape-measured).
CAR_LENGTH_CM = 17.78          # 7 in
CAR_WIDTH_CM = 10.16           # 4 in
CAR_WHEEL_DIAMETER_CM = 6.06   # implied by the 2026-12-08 tape check (was 6.35, 2.5 in)
CAR_WHEEL_WIDTH_CM = 2.54      # 1 in

# --- Web remote (MODE = "web") ---
# Open http://10.194.91.71:8080 on a computer on the same network.
CAR_IP = "10.194.91.71"      # the Uno Q's address; the server still listens on every interface
WEB_PORT = 8080
WEB_MAX_SPEED = 75           # cm/s, each wheel, manual driving (100% duty in the air; less on the floor)
# Manual Left/Right (see web.py speeds): tank steer — one wheel forward, one reverse.
WEB_HEARTBEAT_S = 3.0        # self-driving modes stop if the page is gone this long

# --- Lidar (STL19P / LD19) ---
# Wired to the microcontroller: lidar TX -> D0, 5V -> Uno 5V, GND shared.
# The angle offset and sector width are in sketch/sketch.ino.
LIDAR_BAUD = 230400

# --- Wheel speed controller ---
# Lives entirely in sketch/sketch.ino (KF_LEFT/KF_RIGHT feed-forward from the
# duty-cycle benchmark, PWM_OFFSET_* breakaway, KP_SPEED/KI_SPEED/I_LIMIT, and
# KP_STRAIGHT_HOLD). Python only sends target wheel speeds, so there is nothing
# to set here. Re-run the duty-cycle test and edit the sketch if the battery,
# the driver, or CM_PER_TICK changes.

# --- Loop ---
LOOP_HZ = 20
