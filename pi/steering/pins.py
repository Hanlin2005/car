"""Raspberry Pi pins for the servo-steered car. Numbers are BCM GPIO numbers (the "GPIO17"
names), not the position on the 40-pin header. They are the same suggested pins as pi/car/python/pins.py.
"""

# Two back axle motors, DRV8833. Forward is IN1, back is IN2.
LEFT_IN1 = 17            # DRV8833 AIN1
LEFT_IN2 = 27            # DRV8833 AIN2
RIGHT_IN1 = 22           # DRV8833 BIN2
RIGHT_IN2 = 13           # DRV8833 BIN1
PWM_HZ = 2000            # lgpio times motor PWM in software, up to 10 kHz

# Gyro (BNO085): GPIO23 SDA, GPIO24 SCL, a software I2C bus that setup.sh turns on.
IMU_I2C_BUS = 3

# Steering servo signal. GPIO18 is a hardware PWM pin: the pulse is timed by the chip, so the
# servo does not twitch. Turn the hardware PWM on once (then reboot):
#     echo "dtoverlay=pwm,pin=18,func=2" | sudo tee -a /boot/firmware/config.txt
# Without it the servo is timed in software by lgpio, which can jitter a little.
SERVO_PIN = 18
SERVO_PWM_CHIP = 0       # /sys/class/pwm/pwmchip<N>, channel 0 is GPIO18 (or GPIO12)
SERVO_PWM_CHANNEL = 0

# Lamps stay on all the time when LAMPS_ON: on the old car the servo took its 5 V from a rear
# light. On the Pi power the servo from its own 5-6 V supply (common ground with the Pi) and
# set this to False if the lamps do not need to be on.
LAMPS_ON = True
REAR_LIGHT_1 = 21
REAR_LIGHT_2 = 25
HEADLIGHTS = 26

# Differential steering (page checkbox, off at start). Measure these on the car and change them:
WHEELBASE_CM = 20.0      # front axle to rear axle
TRACK_CM = 14.0          # distance between the two rear wheels
SERVO_CENTER_US = 1375   # servo pulse that points the wheels straight ahead
STEER_DEG_PER_US = 0.05  # wheel angle per microsecond away from centre (about 14 deg at 1660)
STEER_DIRECTION = 1      # -1 if a higher pulse turns the car right instead of left
