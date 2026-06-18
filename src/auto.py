from microbit import *
import radio
import math

GROUP = 42
MY_ID = 0
ALT_ID = 8

SENS_TURN = 1
ANGLE_SIGN = -1
ANGLE_OFFSET_DEG = 0.0

KP_DIST = 320
KP_ANG = 75
KP_ANG_AIM = 38

VITESSE_MAX = 200
VITESSE_MAX_ROT = 100
VITESSE_AIM_MAX = 85
VITESSE_AIM_ROT = 55
VITESSE_MIN_FWD = 45
VITESSE_MIN_ROT = 38

TIMEOUT_MS = 1200
LOOP_MS = 30

GOAL_RIGHT_X = 0.70
GOAL_RIGHT_Y = (0.11 + -0.11) / 2.0
GOAL_LEFT_X = -0.58
GOAL_LEFT_Y = (0.13 + -0.30) / 2.0
GOAL_SIDE = 1
BACK_DIST = 0.18
POS_TOL = 0.07
KICK_DIST = 0.22
KICK_ANGLE_OK = math.radians(12)
KICK_PWM = 255
KICK_MS = 280
RECENTER_MAX = 110
RECENTER_ROT_MAX = 75
WHEEL_RADIUS = 0.0215
WHEEL_BASE = 0.085
TICKS_PER_TURN = 78.0
M_PER_TICK = (2.0 * math.pi * WHEEL_RADIUS) / TICKS_PER_TURN
SAVE_PERIOD_MS = 300
RETURN_STOP_DIST = 0.05
STUCK_MS = 900
STUCK_EPS = 0.018
ESCAPE_PWM = 95
ESCAPE_TURN = 70
ESCAPE_BACK_MS = 650
ESCAPE_SPIN_MS = 315
ESCAPE_COOLDOWN_MS = 350

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
ENCODERS = 0x04
FORWARD, BACKWARD = 1, 2
V_HW_MAX = 255

rx = ry = None
ra = 0.0
bx = by = None
last_pose = 0
last_ball = 0
left_sign = 0
right_sign = 0
last_left_ticks = 0
last_right_ticks = 0
odom_x = None
odom_y = None
odom_theta = 0.0
last_seen_x = None
last_seen_y = None
last_seen_save = 0
stuck_x = None
stuck_y = None
stuck_since = 0
last_escape = 0


def clamp(v, mini, maxi):
    if v < mini:
        return mini
    if v > maxi:
        return maxi
    return v


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def i2c_write(data):
    try:
        i2c.write(ADDR, bytearray(data))
    except OSError:
        pass


def i2c_read(reg, n):
    try:
        i2c.write(ADDR, bytearray([reg]))
        return i2c.read(ADDR, n)
    except OSError:
        return None


def read_encoders():
    d = i2c_read(ENCODERS, 4)
    if d is None or len(d) < 4:
        return None
    return d[0] * 256 + d[1], d[2] * 256 + d[3]


def delta16(now, old):
    d = now - old
    if d > 32767:
        d -= 65536
    elif d < -32768:
        d += 65536
    return d


def _set_roue(reg, cmd):
    global left_sign, right_sign
    cmd = clamp(cmd, -V_HW_MAX, V_HW_MAX)
    if cmd >= 0:
        i2c_write([reg, FORWARD, int(cmd)])
        sign = 1 if cmd > 0 else 0
    else:
        i2c_write([reg, BACKWARD, int(-cmd)])
        sign = -1
    if reg == DIR_LEFT:
        left_sign = sign
    else:
        right_sign = sign


def move(cmd_v, cmd_w):
    _set_roue(DIR_LEFT, cmd_v - cmd_w)
    _set_roue(DIR_RIGHT, cmd_v + cmd_w)


def stop():
    global left_sign, right_sign
    i2c_write([0x00, 0, 0, 0, 0])
    left_sign = 0
    right_sign = 0


def goal_center():
    if GOAL_SIDE == 1:
        return GOAL_LEFT_X, GOAL_LEFT_Y
    return GOAL_RIGHT_X, GOAL_RIGHT_Y


def dist2(x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    return math.sqrt(dx * dx + dy * dy)


def reset_odom(x, y, theta):
    global odom_x, odom_y, odom_theta, last_left_ticks, last_right_ticks
    odom_x = x
    odom_y = y
    odom_theta = theta
    enc = read_encoders()
    if enc is not None:
        last_left_ticks, last_right_ticks = enc


def update_odom():
    global odom_x, odom_y, odom_theta, last_left_ticks, last_right_ticks
    if odom_x is None:
        return
    enc = read_encoders()
    if enc is None:
        return
    left_now, right_now = enc
    dl_ticks = abs(delta16(left_now, last_left_ticks)) * left_sign
    dr_ticks = abs(delta16(right_now, last_right_ticks)) * right_sign
    last_left_ticks, last_right_ticks = left_now, right_now
    dl = dl_ticks * M_PER_TICK
    dr = dr_ticks * M_PER_TICK
    dc = (dl + dr) / 2.0
    da = (dr - dl) / WHEEL_BASE
    odom_x += dc * math.cos(odom_theta + da / 2.0)
    odom_y += dc * math.sin(odom_theta + da / 2.0)
    odom_theta = wrap(odom_theta + da)


def kick():
    display.show(Image.DIAMOND)
    move(KICK_PWM, 0)
    sleep(KICK_MS)
    stop()
    sleep(350)


def escape_stuck():
    display.show(Image.SAD)
    t0 = running_time()
    while running_time() - t0 < ESCAPE_BACK_MS:
        move(-ESCAPE_PWM, ESCAPE_TURN)
        sleep(LOOP_MS)
        update_odom()
    t0 = running_time()
    while running_time() - t0 < ESCAPE_SPIN_MS:
        move(0, ESCAPE_PWM)
        sleep(LOOP_MS)
        update_odom()
    t0 = running_time()
    while running_time() - t0 < ESCAPE_BACK_MS:
        move(ESCAPE_PWM, -ESCAPE_TURN)
        sleep(LOOP_MS)
        update_odom()
    stop()


def check_stuck(cmd_v):
    global stuck_x, stuck_y, stuck_since, last_escape
    if rx is None or cmd_v < VITESSE_MIN_FWD:
        stuck_x = None
        stuck_y = None
        stuck_since = 0
        return False
    now = running_time()
    if now - last_escape < ESCAPE_COOLDOWN_MS:
        return False
    if stuck_x is None:
        stuck_x = rx
        stuck_y = ry
        stuck_since = now
        return False
    if dist2(rx, ry, stuck_x, stuck_y) <= STUCK_EPS:
        if now - stuck_since > STUCK_MS:
            stuck_x = rx
            stuck_y = ry
            stuck_since = now
            escape_stuck()
            last_escape = running_time()
            stuck_x = None
            stuck_y = None
            stuck_since = 0
            return True
    else:
        stuck_x = rx
        stuck_y = ry
        stuck_since = now
    return False


def good_id(value):
    return value == MY_ID or value == ALT_ID


def maj_radio():
    global rx, ry, ra, bx, by, last_pose, last_ball
    msg = radio.receive()
    while msg is not None:
        p = str(msg).strip().split(",")
        if len(p) >= 3:
            try:
                if p[0] == "R" and len(p) >= 5 and good_id(int(p[1])):
                    rx = float(p[2])
                    ry = float(p[3])
                    ra = float(p[4])
                    last_pose = running_time()
                elif p[0] == "T" and len(p) >= 4 and good_id(int(p[1])):
                    bx = float(p[2])
                    by = float(p[3])
                    last_ball = running_time()
                elif p[0] == "B" and len(p) >= 3:
                    bx = float(p[1])
                    by = float(p[2])
                    last_ball = running_time()
            except ValueError:
                pass
        msg = radio.receive()


display.show(Image.NO)
while ADDR not in i2c.scan():
    display.show(Image.NO)
    sleep(200)

radio.config(group=GROUP, power=7)
radio.on()
stop()
display.show(Image.HAPPY)

while True:
    maj_radio()
    update_odom()

    now = running_time()
    if rx is None:
        stop()
        display.show(Image.SQUARE_SMALL)
        sleep(LOOP_MS)
        continue

    cap = math.radians(ANGLE_SIGN * ra + ANGLE_OFFSET_DEG)
    pose_ok = (now - last_pose) <= TIMEOUT_MS
    ball_ok = bx is not None and (now - last_ball) <= TIMEOUT_MS
    if pose_ok:
        reset_odom(rx, ry, cap)
        if now - last_seen_save > SAVE_PERIOD_MS:
            last_seen_x = rx
            last_seen_y = ry
            last_seen_save = now

    if not pose_ok or not ball_ok:
        if odom_x is None or last_seen_x is None:
            stop()
            display.show(Image.SQUARE_SMALL)
            sleep(LOOP_MS)
            continue
        dx = last_seen_x - odom_x
        dy = last_seen_y - odom_y
        dist = math.sqrt(dx * dx + dy * dy)
        if dist < RETURN_STOP_DIST:
            stop()
            display.show(Image.SQUARE_SMALL)
            sleep(LOOP_MS)
            continue
        err = wrap(math.atan2(dy, dx) + math.pi - odom_theta)
        cmd_v = clamp(KP_DIST * dist, 0, RECENTER_MAX)
        f = math.cos(err)
        if f < 0.0:
            f = 0.0
        cmd_v = -cmd_v * f
        cmd_w = clamp(SENS_TURN * KP_ANG * err, -RECENTER_ROT_MAX, RECENTER_ROT_MAX)
        if -VITESSE_MIN_FWD < cmd_v < -1:
            cmd_v = -VITESSE_MIN_FWD
        if abs(err) > math.radians(6):
            if 0 <= cmd_w < VITESSE_MIN_ROT:
                cmd_w = VITESSE_MIN_ROT
            elif -VITESSE_MIN_ROT < cmd_w < 0:
                cmd_w = -VITESSE_MIN_ROT
        display.show(Image.SQUARE_SMALL)
        move(cmd_v, cmd_w)
        sleep(LOOP_MS)
        continue

    gx, gy = goal_center()
    gbx = gx - bx
    gby = gy - by
    gb_dist = math.sqrt(gbx * gbx + gby * gby)
    if gb_dist < 0.001:
        stop()
        sleep(LOOP_MS)
        continue

    ux = gbx / gb_dist
    uy = gby / gb_dist
    px = bx - ux * BACK_DIST
    py = by - uy * BACK_DIST
    place_dist = dist2(rx, ry, px, py)
    ball_dist = dist2(rx, ry, bx, by)
    shoot_angle = math.atan2(gby, gbx)
    aiming = False

    if place_dist < POS_TOL:
        aiming = True
        err = wrap(shoot_angle - cap)
        if abs(err) < KICK_ANGLE_OK and ball_dist < KICK_DIST:
            kick()
            continue
        dist = ball_dist
        if abs(err) > KICK_ANGLE_OK:
            dist = 0
    else:
        dx = px - rx
        dy = py - ry
        dist = place_dist
        err = wrap(math.atan2(dy, dx) - cap)

    cmd_v = clamp(KP_DIST * dist, 0, VITESSE_MAX)
    f = math.cos(err)
    if f < 0.0:
        f = 0.0
    cmd_v = cmd_v * f

    if aiming:
        cmd_v = clamp(cmd_v, 0, VITESSE_AIM_MAX)
        cmd_w = clamp(SENS_TURN * KP_ANG_AIM * err, -VITESSE_AIM_ROT, VITESSE_AIM_ROT)
    else:
        cmd_w = clamp(SENS_TURN * KP_ANG * err, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)

    if cmd_v > 1 and cmd_v < VITESSE_MIN_FWD:
        cmd_v = VITESSE_MIN_FWD
    if abs(err) > math.radians(6):
        if 0 <= cmd_w < VITESSE_MIN_ROT:
            cmd_w = VITESSE_MIN_ROT
        elif -VITESSE_MIN_ROT < cmd_w < 0:
            cmd_w = -VITESSE_MIN_ROT

    if check_stuck(cmd_v):
        sleep(LOOP_MS)
        continue

    display.show(Image.ARROW_E)
    move(cmd_v, cmd_w)
    sleep(LOOP_MS)
    