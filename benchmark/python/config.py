"""Settings for the Car Benchmark app. Units: cm, cm/s, seconds."""

CM_PER_TICK = 0.098      # nominal wheel distance per encoder tick (same as the car app). Raw ticks are
                         # recorded too, so any other value can be applied afterwards.
WEB_PORT = 8080
MAX_TIME_DEFAULT_S = 10  # a run is stopped automatically after this long (the page can change it)
PAGE_LOST_S = 1.5        # stop a run if the web page has not been heard from for this long
SETTLE_SPEED_CMPS = 0.3  # "stopped" = both wheels slower than this ...
SETTLE_HOLD_S = 0.5      # ... for this long
SETTLE_MAX_S = 5.0       # give up waiting for the car to stop rolling after this long
