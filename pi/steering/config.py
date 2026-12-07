"""Settings for the Servo Car Test app. Camera values match the car app."""

WEB_PORT = 8080

CAMERA_SOURCE = "usb"        # "usb" = USB webcam on /dev/video<CAMERA_INDEX>, "csi" = ribbon camera via libcamera
CAMERA_INDEX = 0             # only used when CAMERA_SOURCE = "usb"
CAMERA_FLIP = "none"          # "none" | "180" | "horizontal" | "vertical"
CAMERA_SENSOR_WIDTH = 816
CAMERA_SENSOR_HEIGHT = 612
CAMERA_FPS = 30
FRAME_WIDTH = 320
FRAME_HEIGHT = 240
CAMERA_WHITE_BALANCE = False
STREAM_FPS = 15
