from microbit import *
import utime


ADDR = 0x10
TARGET_TICKS = 80 / (2 * 3.14159265 * 0.0215)
KP, KI, KD = 0.8, 0, 0.15
MAX_SPEED = 200
MIN_SPEED = 45  # smallest speed that reliably overcomes the motors' static friction
OBSTACLE_CM = 20  # stop if something is closer than this many cm
SENSOR_INTERVAL_MS = 100  # how often to poll the echo sensor (keeps the loop fast)

position_ticks = 0
previous_left = 0
previous_right = 0
integral = 0
previous_error = 0
running = False
last_direct = -1
last_speed = -1


last_distance_cm = 999
last_sensor_ms = -SENSOR_INTERVAL_MS

# Only time the echo out to a little past the obstacle threshold. A full ~5 m
# (30 ms) timeout means that in open space (no echo returns) *every* call
# busy-waits the whole 30 ms. Called once per loop, that stalls the control loop
# so much that real encoder deltas grow past the `< 100` glitch filter in
# update_position() -> position_ticks stops updating -> the PID never sees the
# target reached -> the robot drives forward forever.
ECHO_TIMEOUT_US = int((OBSTACLE_CM + 15) * 2 / 0.0343)


def measure_distance_cm():
    # Ultrasonic ranging: send a 10µs trigger pulse, then time the echo.
    pin8.write_digital(0)
    utime.sleep_us(2)
    pin8.write_digital(1)
    utime.sleep_us(10)
    pin8.write_digital(0)

    t0 = utime.ticks_us()
    while pin12.read_digital() == 0:
        if utime.ticks_diff(utime.ticks_us(), t0) > ECHO_TIMEOUT_US:
            return 999

    start = utime.ticks_us()
    while pin12.read_digital() == 1:
        if utime.ticks_diff(utime.ticks_us(), start) > ECHO_TIMEOUT_US:
            return 999

    duration_us = utime.ticks_diff(utime.ticks_us(), start)
    return duration_us * 0.0343 / 2


def get_distance_cm():
    # Throttle the slow, blocking ping to once per SENSOR_INTERVAL_MS and return
    # the cached reading in between, so the obstacle check keeps the loop fast.
    global last_distance_cm, last_sensor_ms
    now = utime.ticks_ms()
    if utime.ticks_diff(now, last_sensor_ms) >= SENSOR_INTERVAL_MS:
        last_distance_cm = measure_distance_cm()
        last_sensor_ms = now
    return last_distance_cm


ADDR = 0x10
TARGET_TICKS = 80 / (2 * 3.14159265 * 0.0215)
KP, KI, KD = 0.8, 0, 0
MAX_SPEED = 200

position_ticks = 0
previous_left = 0
previous_right = 0
integral = 0
previous_error = 0
running = False
last_direct = -1
last_speed = -1


def read_register(register):
    i2c.write(ADDR, bytes([register]))
    return i2c.read(ADDR, 4)


def coders():
    data = read_register(4)
    return (data[0] << 8) | data[1], (data[2] << 8) | data[3]


def direction(value):
    return 1 if value == 1 else -1 if value == 2 else 0


def motor(command):
    global last_direct, last_speed
    speed = min(MAX_SPEED, int(abs(command))) if command else 0
    direct = 1 if command > 0 else 2 if command < 0 else 0
    if direct == last_direct and speed == last_speed:
        return
    i2c.write(ADDR, bytes([0, direct, speed, direct, speed]))
    last_direct, last_speed = direct, speed


def reset_and_start():
    global position_ticks, previous_left, previous_right
    global integral, previous_error, running
    motor(0)
    i2c.write(ADDR, bytes([4, 0, 0, 0]))
    sleep(20)
    previous_left, previous_right = coders()
    position_ticks = integral = previous_error = 0
    running = True
    display.show(Image.ARROW_N)


def update_position():
    global position_ticks, previous_left, previous_right
    left, right = coders()
    motor_data = read_register(0)
    left_delta = (left - previous_left) & 0xFFFF
    right_delta = (right - previous_right) & 0xFFFF
    if left_delta < 100 and right_delta < 100:
        position_ticks += (
            left_delta * direction(motor_data[0])
            + right_delta * direction(motor_data[2])
        ) / 2
    previous_left, previous_right = left, right


def pid():
    global integral, previous_error
    error = TARGET_TICKS - position_ticks
    integral += error * 0.01
    derivative = (error - previous_error) / 0.01
    previous_error = error
    command = KP * error + KI * integral + KD * derivative
    # Forward-only: never command a reverse, so once the robot reaches (or
    # slightly overshoots) the target it simply stops instead of driving back
    # and forth. The KD term sheds speed as the error shrinks, letting it
    # decelerate smoothly into the target rather than slamming in at MIN_SPEED.
    if command <= 0:
        motor(0)
        display.show(Image.TARGET)
        return
    # Floor at MIN_SPEED so a small remaining error can still overcome static
    # friction (e.g. when resuming from a standstill after an obstacle) instead
    # of stalling short of the target.
    command = max(command, MIN_SPEED)
    motor(command)
    display.show(Image.ARROW_N)


display.show(Image.NO)
while ADDR not in i2c.scan():
    sleep(100)

reset_and_start()

while True:
    if button_a.was_pressed():
        reset_and_start()
    if button_b.was_pressed():
        motor(0)
        running = False
        display.show(Image.SQUARE_SMALL)

    update_position()
    if running:
        if get_distance_cm() < OBSTACLE_CM:
            motor(0)
            display.show(Image.SQUARE_SMALL)
        else:
            pid()
    sleep(10)