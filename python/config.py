# All tunable numbers in one place.
# The microcontroller pins are in sketch/pins.h.

# --- Lane following: a PID on where the car is in its lane ---
# The error is the car's sideways position minus the centre of its lane, in lane widths (+ = too far right).
# A PID on it gives one number, the correction. Only its SIGN is used, to pick which way to turn:
#     correction > 0 (car too far right) -> turn left:  right wheel TURN_PWM, left wheel 0
#     correction < 0 (car too far left)  -> turn right: left wheel TURN_PWM, right wheel 0
# The driven wheel pushes the nose away from itself. There is no straight state and no threshold: the car
# is always turning one way or the other.
# Nothing else: no speed, no distances, no wheel model, no encoders, no path.
#
# These are first guesses, not tuned on the car. The page has boxes to change them while it runs.
TURN_PWM = 80.0              # PWM percent of the wheel that is on (the other wheel is 0)
KP = 8.0                     # correction per lane width of error (its sign picks the turn; size only matters
                             # through how it adds up with the I and D parts)
KI = 1.0                     # per second: slowly removes a steady error (one wheel weaker than the other)
KD = 15.0                    # per (lane width / second): damps the swinging; the camera sees the lane late
                             # and the offset is a double integral of the steering, so this term matters
D_FILTER = 0.3               # 0-1, weight of each new sample in the smoothed error rate
D_JUMP = 0.5                 # an error that jumps by more than this (lane widths) in one frame is the lane
                             # being re-labelled, not the car moving: that frame has no D term
I_MAX = 8.0                  # PWM percent: the I part never adds more than this
MAX_CORRECTION = 25.0        # PWM percent: the correction never exceeds this
LOST_HOLD_S = 0.3            # no lane this long: keep the last PWM (a few dropped frames)
LOST_STOP_S = 1.0            # no lane this long: stop and end the run
MERGE_RAMP_S = 2.5           # seconds the S-shaped curve (scurve.py) takes to go from the car to the next lane's
                             # centre. The PID follows this curve as its target during a merge. It is in TIME, so it has
                             # to suit the car's speed: about 80 cm divided by the forward speed (30 cm/s -> 2.7 s). Too
                             # short for the car and it falls behind the curve and swings across the lane.
MERGE_SHARPNESS = 1.0        # the page's Merge slider: the S takes MERGE_RAMP_S / this long (2.0 = twice as quick)
MERGE_CURVE_LENGTH_CM = 80   # ONLY for drawing the S on the camera and top-down views: how far ahead its whole length
                             # is drawn. The PID follows the curve in time, so the car's real speed sets the real length.
MERGE_TIMEOUT_S = 4.0        # stop if the car is not settled in the new lane this long after the S has ended
MERGE_SETTLE_S = 0.4         # the car must stay within MERGE_DONE_WIDTHS of the new centre this long
MERGE_DONE_WIDTHS = 0.15     # lateral tolerance in lane widths (2.9 cm)
START_DELAY_S = 3.0          # after Start, wait this long before the wheels move
WEB_HEARTBEAT_S = 3.0        # the run stops if the page has not been heard from this long
RECORD_RUNS = True           # write a CSV of each run (error, P, I, D, PWM) to runs/

# --- Manual driving on the page ---
MANUAL_PWM = 60.0            # PWM percent for the arrows (turning: one wheel forward, one back)

# --- Obstacle stop (done inside sketch/sketch.ino) ---
# The VL53L1X and the lidar brake the car when something is closer than STOP_DISTANCE_CM in front
# while following. The number is in sketch/sketch.ino (STOP_DISTANCE_CM), not here.


# --- Camera (MIPI-CSI camera on the UNO Media Carrier) ---
CAMERA_SOURCE = "csi"        # "csi" = Media Carrier camera via libcamera, "usb" = USB webcam
CAMERA_INDEX = 0             # /dev/video0, only used when CAMERA_SOURCE = "usb"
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
                             # the follower still run on every frame; drawing and JPEG encoding cost ~14 ms each.
CAMERA_FPS = 30              # asked of libcamera. The camera made 60 fps, but the vision loop only used 12-25;
                             # the extra frames cost about a core and a half of software image processing
                             # (debayer), which the lane detector then had to share the board with.
FRAME_WIDTH = 320
FRAME_HEIGHT = 240
# Automatic white balance on every frame. Removes the CSI camera's purple
# cast so the HSV ranges below see the tape's real colors.
CAMERA_WHITE_BALANCE = True


# --- Lane detection (lane_detector.py) ---
LANE_COUNT = 3               # marked lanes on the course (RED|YEL|YEL|RED)
START_LANE = 0               # 0 = leftmost (red|yellow). The detector's first guess, and the tie-break
# Three lanes: RED | YELLOW | YELLOW | RED
#   lane 0 (left)   = red left    + yellow right
#   lane 1 (middle) = yellow left + yellow right
#   lane 2 (right)  = yellow left + red right
# The detector tells the lanes apart by the colors of the pair it follows.
# OpenCV HSV: H 0-179, S 0-255, V 0-255. Red wraps around hue 0.
# Measured on the CSI camera with white balance on: red tape H 6-17,
# yellow tape H 35-40, both S 72-106. The gray floor is S ~13.
LEFT_LINE_HSV_RANGES = [((0, 50, 80), (19, 255, 255)),
                        ((165, 50, 80), (179, 255, 255))]        # red
RIGHT_LINE_HSV_RANGES = [((26, 50, 100), (45, 255, 255))]        # yellow
# Second way to find the tape, for dim or washed-out light where the fixed
# ranges above miss it: tape whose colour differs enough from the floor next to
# it (Lab units, floor noise is about 2-3). Used together with the ranges above.
LANE_RELATIVE_COLOR = True
LANE_REL_YELLOW = 7.0        # how far the yellow (b) has to rise above the local floor
LANE_REL_RED = 7.0           # how far the red (a) has to rise above the local floor. Not tuned yet:
                             # no frame with red tape in dim light has been measured
LANE_REL_FALLBACK_PX = 150   # only used when the fixed ranges above find fewer matching pixels than this
LANE_REL_MAX_FRAC = 0.09     # a relative mask lighting more than this fraction of the region is a
                             # colour edge in the scene, not tape: ignored (it also makes fitting slow)
LANE_REL_SCALE = 8           # the local floor colour is measured at 1/8 size ...
LANE_REL_SIGMA = 3.0         # ... and blurred this many (small) pixels
LANE_WIDTH_CM = 19.05        # The lane width, tape-measured (7.5 in). Only the top-down view and the floor fit
                             # use it, to place the lines on the floor. The follower never sees a distance:
                             # the lane offset it gets is in lane widths.
# Which lane the car is in is decided on the floor, not on the image: each
# tape line is mapped to the floor and its sideways distance from the car is
# matched against the RED|YEL|YEL|RED pattern. That works at any heading.
LANE_LOCATE_TOL = 0.35       # lane widths; how far a line may miss its slot and still count
LANE_SWITCH_HYST = 0.15      # lane widths past a line before the detector calls it the next lane (no flip-flop on the line)
LANE_REF_BEHIND_CAMERA_CM = 0  # judge the lane at this point behind the camera (0 = camera; set to the camera-to-axle distance to judge at the wheels)
LANE_ROI_TOP = 0.55          # ignore the top 55% of the image (above the road; the floor's horizon is ~52%)
LANE_BANDS = 8               # row bands used to fit each line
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
LANE_DEFAULT_WIDTH_FRAC = 0.8   # lane width guess (fraction of image width) before both lines seen
LANE_MIN_WIDTH_FRAC = 0.4       # narrower than this = bad detection, don't learn it (a real lane is ~0.7-0.9 here)
LANE_HORIZON_FRAC = 0.4      # horizon row guess (fraction of image height); learned once both lines are seen
LANE_HORIZON_MIN_FRAC = 0.28 # only learn a horizon inside this band of the image height. A wrong
LANE_HORIZON_MAX_FRAC = 0.52 # pair mid lane-change once taught row 52 of 240 (true ~105) and the
                             # floor fit then rejected the real pair until the next Run (2026-11-22).
CAMERA_HFOV_DEG = 62         # camera horizontal field of view (TODO: set from the CSI camera's spec; 62 was the C920)
SHOW_LANES = True            # draw the detected lines on the camera video

# Top-down view on the web page (birdseye.py). Only drawn while the page shows it.
BIRDSEYE_RANGE_CM = 120       # how far ahead of the camera it shows
BIRDSEYE_HALF_WIDTH_CM = 45 # how far to each side
BIRDSEYE_PX_PER_CM = 2.5
# The car as drawn on the top-down view, front edge at the camera (0 cm ahead), body behind it: a 7 x 4 inch body
# with two big wheels (2.5 inch across, 1 inch wide) on its sides at the front, sticking out past it. Only a drawing:
# nothing in the steering uses it.
CAR_BODY_LENGTH_CM = 17.78    # 7 in
CAR_BODY_WIDTH_CM = 10.16     # 4 in
CAR_WHEEL_DIAMETER_CM = 6.35  # 2.5 in, along the car
CAR_WHEEL_WIDTH_CM = 2.54     # 1 in, across the car

# --- Web page ---
CAR_IP = "10.194.91.71"      # the Uno Q's address; the server still listens on every interface
WEB_PORT = 8080
