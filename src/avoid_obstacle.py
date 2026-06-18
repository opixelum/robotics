from microbit import *
import utime
from math import sin, cos, atan2, sqrt, pi

# ---------------------------------------------------------------------------
# Maqueen Plus V1 waypoint navigation WITH obstacle avoidance (micro:bit)
#
# Mission: start at A (0, 0) and drive straight to C. While heading for C we
# watch the front ultrasonic sensor; if an obstacle appears we stop, detour
# through B, and then continue to C.
#
#   A --(clear)--------------------------------> C
#   A --(obstacle)--> B --------------------> C
#
# The robot tracks its pose (x, y, theta) by integrating the wheel encoders
# (differential-drive odometry). It reaches a target point in two PID phases:
#   1. ROTATE in place until it faces the target  -> heading PID
#   2. DRIVE straight to the target               -> distance PID (+ heading hold)
#
# The echo-sensor code is copied in here on purpose so this single file can be
# flashed to the controller without any extra imports.
# ---------------------------------------------------------------------------

ADDR = 0x10

# ---- Hardware / calibration constants -------------------------------------
WHEEL_RADIUS = 0.0215                                   # m
TICKS_PER_REV = 80                                      # encoder ticks / wheel revolution
TICKS_PER_METER = TICKS_PER_REV / (2 * pi * WHEEL_RADIUS)   # ~592 ticks per metre
WHEEL_BASE = 0.08                                  # m, wheel-to-wheel spacing -- CALIBRATE!
#   WHEEL_BASE drives heading accuracy. If the robot consistently over/under-
#   turns, tune this value: too small -> over-rotates, too large -> under-rotates.

# ---- Speed limits (motor units, same scale as the original code) ----------
MAX_SPEED = 200
MIN_SPEED = 45            # smallest speed that reliably overcomes static friction
TURN_MAX_SPEED = 60      # cap turning speed so we don't overshoot the heading
TURN_MIN_SPEED = 40       # MUST exceed the wheels' static-friction breakaway, or the
                          # final approach just buzzes without moving. Lower = finer
                          # but stalls; raise until residual errors always correct.

# ---- Tolerances ------------------------------------------------------------
ANGLE_TOL = 0.03       # rad (~1.7 deg): heading is "good enough" below this. MUST be > 0
DIST_TOL = 0.02        # m (2 cm): position is "reached" below this. MUST be > 0
INTEGRAL_BAND = 0.35   # rad (~20 deg): only accumulate the angle integral within
                       # this band of the target (conditional integration / anti-windup)
HEADING_FADE_DIST = 0.10  # m: fade out steering over the last 10 cm of a drive

# ---- PID gains (tune on the real robot) -----------------------------------
KP_ANG, KI_ANG, KD_ANG = 50.0, 0.0, 8.0         # rotate-in-place heading PID
KP_DIST, KI_DIST, KD_DIST = 450.0, 0.0, 20.0    # drive-forward distance PID
KP_HOLD = 80.0                                  # keep facing the target while driving

# ---- Obstacle detection (ultrasonic front sensor) -------------------------
OBSTACLE_CM = 20          # treat anything closer than this (cm) as an obstacle
SENSOR_INTERVAL_MS = 100  # how often to actually ping (keeps the control loop fast)
# Only time the echo out to a little past the obstacle threshold. A full ~5 m
# (30 ms) timeout means that in open space (no echo returns) *every* call
# busy-waits the whole 30 ms, which would stall the control/odometry loop badly.
ECHO_TIMEOUT_US = int((OBSTACLE_CM + 15) * 2 / 0.0343)

last_distance_cm = 999
last_sensor_ms = -SENSOR_INTERVAL_MS

# ---- Pose + odometry state -------------------------------------------------
x = 0.0
y = 0.0
theta = 0.0
prev_left = 0
prev_right = 0
left_sign = 0             # sign of the last commanded left-wheel direction (+1/-1/0)
right_sign = 0


# ---------------------------------------------------------------------------
# Low-level I2C / motor / encoder helpers
# ---------------------------------------------------------------------------
def read_register(register):
    i2c.write(ADDR, bytes([register]))
    return i2c.read(ADDR, 4)


def coders():
    d = read_register(4)
    return (d[0] << 8) | d[1], (d[2] << 8) | d[3]


def motors(left_cmd, right_cmd):
    # Drive the two wheels independently. dir 1 = forward, 2 = backward, 0 = stop.
    global left_sign, right_sign
    ld = 1 if left_cmd > 0 else 2 if left_cmd < 0 else 0
    rd = 1 if right_cmd > 0 else 2 if right_cmd < 0 else 0
    ls = min(MAX_SPEED, int(abs(left_cmd)))
    rs = min(MAX_SPEED, int(abs(right_cmd)))
    i2c.write(ADDR, bytes([0, ld, ls, rd, rs]))
    left_sign = 1 if ld == 1 else -1 if ld == 2 else 0
    right_sign = 1 if rd == 1 else -1 if rd == 2 else 0


def stop():
    motors(0, 0)


def normalize(a):
    # Wrap an angle to (-pi, pi].
    while a > pi:
        a -= 2 * pi
    while a < -pi:
        a += 2 * pi
    return a


# ---------------------------------------------------------------------------
# Ultrasonic ranging (copied so this file is self-contained).
# pin8 = trigger, pin12 = echo.
# ---------------------------------------------------------------------------
def measure_distance_cm():
    # Send a 10us trigger pulse, then time how long the echo line stays high.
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


def obstacle_ahead():
    return get_distance_cm() < OBSTACLE_CM


# ---------------------------------------------------------------------------
# Odometry: integrate encoder deltas into the (x, y, theta) pose.
# Encoders count up regardless of direction, so we apply the commanded sign
# of each wheel (left_sign / right_sign) to recover signed travel.
# ---------------------------------------------------------------------------
def update_odometry():
    global x, y, theta, prev_left, prev_right
    left, right = coders()
    dl_ticks = (left - prev_left) & 0xFFFF
    dr_ticks = (right - prev_right) & 0xFFFF
    prev_left, prev_right = left, right
    # Guard against 16-bit wraparound / glitches: a real per-loop delta is only
    # a handful of ticks, a glitch is tens of thousands.
    if dl_ticks >= 1000 or dr_ticks >= 1000:
        return
    dl = dl_ticks * left_sign / TICKS_PER_METER          # left wheel travel (m)
    dr = dr_ticks * right_sign / TICKS_PER_METER         # right wheel travel (m)
    dc = (dl + dr) / 2.0                                 # centre travel (m)
    dth = (dr - dl) / WHEEL_BASE                         # heading change (rad)
    x += dc * cos(theta + dth / 2.0)
    y += dc * sin(theta + dth / 2.0)
    theta = normalize(theta + dth)


# ---------------------------------------------------------------------------
# Phase 1: rotate in place to a target heading (heading PID).
# Returns True on success, False if interrupted by button B.
# ---------------------------------------------------------------------------
def rotate_to(target_theta):
    display.show(Image.ARROW_E)
    integral = 0.0
    # Seed prev_error with the current error so the first derivative isn't a huge
    # spike (a 0 -> full-error jump on loop one would slam the command to the cap).
    prev_error = normalize(target_theta - theta)
    settled = 0
    last = utime.ticks_us()
    while True:
        if button_b.was_pressed():
            stop()
            return False
        update_odometry()

        now = utime.ticks_us()
        dt = utime.ticks_diff(now, last) / 1000000.0
        if dt <= 0:
            dt = 0.001
        last = now

        error = normalize(target_theta - theta)

        # Inside the tolerance band: STOP and confirm. Do not keep nudging the
        # wheels here, or the friction-floor speed would shove us back out of
        # the band and the heading would never lock on.
        if abs(error) < ANGLE_TOL:
            stop()
            integral = 0.0           # anti-windup while parked on target
            prev_error = error
            settled += 1
            if settled > 5:          # require several stable cycles before driving
                return True
            sleep(5)
            continue
        settled = 0

        derivative = (error - prev_error) / dt
        prev_error = error

        # Anti-windup. While the robot is still far from the target, the P (and D)
        # terms do the work; letting the integral accumulate out here is what makes
        # it blow past the target and then oscillate. So only integrate within
        # INTEGRAL_BAND, and clamp the integral so KI*integral can't exceed the
        # turn-speed cap.
        if abs(error) < INTEGRAL_BAND:
            integral += error * dt
        else:
            integral = 0.0
        if KI_ANG != 0:
            i_limit = TURN_MAX_SPEED / KI_ANG
            integral = max(-i_limit, min(i_limit, integral))

        cmd = KP_ANG * error + KI_ANG * integral + KD_ANG * derivative

        # Clamp magnitude, then apply a friction floor so we still move. Use the
        # lower TURN_MIN_SPEED so the final approach to the target angle is a slow
        # creep that won't blow past the tolerance band.
        s = min(TURN_MAX_SPEED, abs(cmd))
        s = max(TURN_MIN_SPEED, s)
        cmd = s if cmd > 0 else -s

        # Positive error -> need to increase theta (CCW): right wheel forward,
        # left wheel backward.
        motors(-cmd, cmd)
        sleep(5)


# ---------------------------------------------------------------------------
# Phase 2: drive straight to the target point (distance PID + heading hold).
# Returns one of:
#   "reached"     - arrived within DIST_TOL
#   "interrupted" - button B pressed
#   "obstacle"    - (only when watch_obstacle=True) something is within OBSTACLE_CM
# ---------------------------------------------------------------------------
def drive_to(tx, ty, watch_obstacle=False):
    display.show(Image.ARROW_N)
    integral = 0.0
    prev_error = 0.0
    last = utime.ticks_us()
    # Lock the bearing to the target ONCE, now, while we're still far away and
    # the robot is already aimed at it (just finished rotate_to). Recomputing
    # atan2(dy, dx) every loop makes the bearing swing wildly as dx/dy shrink to
    # zero near the target, which jerks the heading-hold term and slews a wheel
    # right before arrival. A fixed reference keeps both wheels synchronised.
    bearing = atan2(ty - y, tx - x)
    cb, sb = cos(bearing), sin(bearing)
    while True:
        if button_b.was_pressed():
            stop()
            return "interrupted"
        # Watch the front sensor while we head for the target. As soon as an
        # obstacle is within range, stop and report it so the caller can detour.
        if watch_obstacle and obstacle_ahead():
            stop()
            return "obstacle"
        update_odometry()

        now = utime.ticks_us()
        dt = utime.ticks_diff(now, last) / 1000000.0
        if dt <= 0:
            dt = 0.001
        last = now

        dx = tx - x
        dy = ty - y
        # Remaining distance projected onto the fixed bearing: stays well-defined
        # all the way in and naturally goes negative if we overshoot.
        forward_err = dx * cb + dy * sb

        if abs(forward_err) < DIST_TOL:
            stop()
            return "reached"

        integral += forward_err * dt
        derivative = (forward_err - prev_error) / dt
        prev_error = forward_err

        v = KP_DIST * forward_err + KI_DIST * integral + KD_DIST * derivative
        if v > MAX_SPEED:
            v = MAX_SPEED
        elif v < -MAX_SPEED:
            v = -MAX_SPEED
        elif 0 < v < MIN_SPEED:       # overcome static friction on the last cm
            v = MIN_SPEED

        # Steer back toward the fixed bearing, but fade the correction to zero
        # over the final HEADING_FADE_DIST so the approach finishes dead straight
        # with both wheels at the same speed.
        heading_err = normalize(bearing - theta)
        w = KP_HOLD * heading_err
        if forward_err < HEADING_FADE_DIST:
            w *= forward_err / HEADING_FADE_DIST

        motors(v - w, v + w)
        sleep(5)


# ---------------------------------------------------------------------------
# Move the robot to a new (x, y) point: rotate to face it, then drive to it.
# When watch_obstacle=True the drive phase reports obstacles instead of plowing
# into them. Returns the drive_to status ("reached"/"interrupted"/"obstacle"),
# or "interrupted" if the rotation was aborted / the point is already reached.
# ---------------------------------------------------------------------------
def update_position(new_pose, watch_obstacle=False):
    tx, ty = new_pose
    dx = tx - x
    dy = ty - y
    if sqrt(dx * dx + dy * dy) < DIST_TOL:
        return "reached"
    if not rotate_to(atan2(dy, dx)):
        return "interrupted"
    sleep(150)                         # settle before driving
    status = drive_to(tx, ty, watch_obstacle)
    stop()
    if status == "reached":
        display.show(Image.TARGET)
    return status


def reset_pose():
    global x, y, theta, prev_left, prev_right
    stop()
    i2c.write(ADDR, bytes([4, 0, 0, 0]))   # reset encoder counters
    sleep(20)
    prev_left, prev_right = coders()
    x = y = theta = 0.0


def test_rotation(degrees):
    # Rotation accuracy test: from a fresh pose (theta = 0), turn in place to
    # `degrees` (CCW positive) using the SAME heading PID the mission uses.
    reset_pose()
    rotate_to(degrees * pi / 180.0)
    stop()
    display.show(Image.YES)


# ---------------------------------------------------------------------------
# Mission: start at A (0, 0). Try to go straight to C. If an obstacle blocks
# the way, detour through B, then continue to C.  Edit B and C below (metres).
# ---------------------------------------------------------------------------
B = (0.5, 0.5)
C = (1, 0)


def run_challenge():
    reset_pose()

    # Head straight for C, watching the front sensor the whole way.
    status = update_position(C, watch_obstacle=True)

    if status == "interrupted":
        stop()
        return

    if status == "obstacle":
        # Blocked on the direct route: detour through B, then on to C.
        display.show(Image.SKULL)
        sleep(300)
        if update_position(B) == "interrupted":
            stop()
            return
        if update_position(C) == "interrupted":
            stop()
            return

    stop()
    display.show(Image.YES)


# Wait until the Maqueen Plus answers on the I2C bus.
display.show(Image.NO)
while ADDR not in i2c.scan():
    sleep(100)

reset_pose()
display.show(Image.HAPPY)

# Press A to run the mission (starts after a 2 s countdown so you can let go and
# step back). Press B to test a 125 deg rotation.
while True:
    if button_a.was_pressed():
        # Short arming delay before the run begins.
        display.show(Image.ARROW_E)
        sleep(2000)
        run_challenge()
    if button_b.was_pressed():
        test_rotation(125)
    sleep(50)
