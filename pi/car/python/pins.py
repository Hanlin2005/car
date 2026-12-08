"""The only place Raspberry Pi pin numbers are set. Numbers are BCM GPIO numbers (the "GPIO17"
names), not the position on the 40-pin header.

These are suggested pins: wire to them, or change them here. They avoid the pins the Pi keeps for
itself: the gyro's I2C (GPIO23 SDA, GPIO24 SCL), I2C (GPIO2 SDA, GPIO3 SCL) for the distance and
light sensors, and the UART (GPIO15 RX) for the lidar.

For now Motor1 is the right wheel and Motor2 is the left wheel, as on the Uno Q.
To swap which physical motor is left, exchange the left and right values.
"""

# Motor2, left wheel, DRV8833 channel A. Forward is IN1, back is IN2.
LEFT_IN1 = 17                 # DRV8833 AIN1
LEFT_IN2 = 27                 # DRV8833 AIN2
LEFT_ENC_A = 5                # encoder A, the tick
LEFT_ENC_B = 6                # encoder B, the direction
INVERT_LEFT_ENCODER = False

# Motor1, right wheel, DRV8833 channel B. Forward is IN1, back is IN2.
RIGHT_IN1 = 22                # DRV8833 BIN2
RIGHT_IN2 = 13                # DRV8833 BIN1
RIGHT_ENC_A = 16
RIGHT_ENC_B = 20
INVERT_RIGHT_ENCODER = True   # match the reversed right motor direction

# Rear 1 is the left indicator, rear 2 is the right indicator.
# Swap these pins if the rear lamps are wired the other way around.
REAR_LIGHT_1 = 21
REAR_LIGHT_2 = 25
HEADLIGHTS = 26

# Lidar TX goes to the Pi's UART RX (GPIO15, header pin 10). Needs the serial port on and the
# serial console off: sudo raspi-config nonint do_serial_hw 0; sudo raspi-config nonint do_serial_cons 1
LIDAR_PORT = "/dev/serial0"
LIDAR_BAUD = 230400

# Gyro (BNO085) at 0x4A on GPIO23 (SDA, header pin 16) and GPIO24 (SCL, header pin 18). Those are
# not hardware I2C pins, so the Pi runs a second, software I2C bus on them. setup.sh adds this line
# to /boot/firmware/config.txt (reboot after):
#     dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24,i2c_gpio_delay_us=1
IMU_I2C_BUS = 3
# Distance sensor (VL53L1X) at 0x29 and light sensor (BH1750) at 0x23, on I2C bus 1:
# GPIO2 (SDA) and GPIO3 (SCL). Needs: sudo raspi-config nonint do_i2c 0
I2C_BUS = 1
IMU_ADDRESS = 0x4A
TOF_ADDRESS = 0x29
LIGHT_ADDRESS = 0x23

# Optional: wire the BNO085's RST pin to a GPIO and set it here so "Restart gyro" on the page can
# reset the chip itself. None: not wired.
IMU_RESET = None

# Motor PWM. lgpio times PWM in software, up to 10 kHz; the Uno Q ran 20 kHz in hardware.
# 2 kHz is steady on a Pi 4 and a little lower than the Uno Q: if a motor whines or the speed
# line in hardware.py is off, this is the first thing to try.
PWM_HZ = 2000
