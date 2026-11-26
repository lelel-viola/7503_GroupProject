#!/usr/bin/env python3
"""Drive the mission in the fake world at real time and stream it to the browser.

    python tools/live_stream.py                       # 1x, pad 0.05, order A,B,C,D
    python tools/live_stream.py --speed 0.5 --fps 8   # slow motion
    python tools/live_stream.py --port 8790 --no-mission   # only serve the page

Then open http://127.0.0.1:8790/ -- MJPEG stream plus pause / resume / abort / restart
buttons.  The picture is the same renderer `tools/render_mission.py` uses for the videos,
so what you see here is what the report video shows: real `game_manager_node.py`, fake
ROS / Nav2 / camera / lift.

Frames are published from inside `World.step`, so the stream is the run itself and not a
replay of a finished log: drop the mission at any point and the last frame you saw is the
last frame that happened.
"""
import argparse
import io
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
PI_STACK = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(PI_STACK, 'tests'))
sys.path.insert(0, HERE)
import sim_harness as H                       # noqa: E402
import render_mission as R                    # noqa: E402
R.SCENARIOS.setdefault('real', {'seed': 1})   # draw_frame only reads the seed for its footer

TRUE = R.TRUE


class Aborted(Exception):
    pass


LOCK = threading.Condition()
FRAME = {'jpeg': None, 'n': 0, 'at': 0.0}
STATUS = {
    'phase': 'starting', 't': 0.0, 'state': None, 'score': 0, 'delivered': 0,
    'carrying': None, 'collisions': {'wall': 0, 'rack': 0}, 'reason': '',
    'pad': 0.05, 'order': 'A,B,C,D', 'seed': 1, 'speed': 1.0, 'fps': 0.0,
    'frames': 0, 'gap': None, 'gap_rack': None, 'ms_frame': 0.0,
}
CTRL = {'pause': False, 'abort': False}
# Page -> simulated chassis, so the keyboard can be checked without the robot.
TELE = {'cmd': (0.0, 0.0, 0.0), 't': -1e9, 'deadman': 0.6}
RUNNER = {'thread': None}
REAL = {'host': None, 'port': 8097}
CAM = {'jpeg': None, 'n': 0}
# False = nobody is watching: do not pull /cam.jpg from the Pi at all.  Each pull
# costs a JPEG encode on the Pi, which is the single biggest CPU load on the 5 V rail.
CAM_WANT = {'on': False}

# ---------------------------------------------------------------- hardware model
# Numbers straight out of the CAR CAD / lift_bridge: 64.88 mm mecanum wheels, wheel
# joints at (+-0.082, +-0.0795), servo S1 travel -88 deg (up) .. 95 deg (down).
WHEEL_R = 0.03244
WHEEL_X, WHEEL_Y = 0.082, 0.0795
SERVO_UP, SERVO_DOWN = -88.0, 95.0
SERVO_RATE = 130.0                     # deg/s, roughly what the S1 horn does at 6 V
SERVO = {'deg': SERVO_DOWN, 'want': False}
HOME = {'target': None}          # sim: (x, y, yaw) the fake chassis drives back to
LIDAR_RANGE = 3.0
# /odom restarts at (0, 0) every time the base comes up, so the dashboard would draw the
# car in the corner of a 3 x 2 m field.  --origin puts the odom frame back where the car
# really is standing (x, y, yaw in field metres / radians).
ORIGIN = (0.0, 0.0, 0.0)
CAM_FWD, CAM_HALF_ANGLE, CAM_RANGE = 0.1086, 0.31, 0.75


def wheel_speeds(vx, vy, wz):
    """Mecanum inverse kinematics, m/s at the four wheels: FL, FR, RL, RR."""
    k = WHEEL_X + WHEEL_Y
    return [vx - vy - wz * k, vx + vy + wz * k, vx + vy - wz * k, vx - vy + wz * k]


# The real chassis mounts its mecanum pairs mirrored, so the firmware needs vy
# and wz negated relative to the ROS twist (serial_base's invert_vy/invert_wz).
# The WHEELS card must undo that, otherwise the rollers animate backwards while
# the robot drives correctly.  The simulated world uses the plain matrix.
CHASSIS_INV_Y = True
CHASSIS_INV_W = True


def chassis_wheels(vx, vy, wz):
    """ROS twist -> the four wheel speeds the real firmware is commanded with."""
    return wheel_speeds(vx, -vy if CHASSIS_INV_Y else vy,
                        -wz if CHASSIS_INV_W else wz)


def lidar_scan(world, n=90):
    """One /scan spin, as (rho, theta) pairs in the chassis frame, racks + walls only."""
    rb = world.robot
    boxes = []
    for k, r in world.racks.items():
        boxes.append((r['x'], r['y'], r['yaw'], 0.07, 0.175))
    out = []
    for i in range(n):
        a = -math.pi + 2 * math.pi * i / n
        theta = rb.yaw + a
        dx, dy = math.cos(theta), math.sin(theta)
        best = LIDAR_RANGE
        for x, y, yaw, hx, hy in boxes:                 # ray vs oriented box (slab test)
            c, s = math.cos(-yaw), math.sin(-yaw)
            ox = (rb.x - x) * c - (rb.y - y) * s
            oy = (rb.x - x) * s + (rb.y - y) * c
            ldx, ldy = dx * c - dy * s, dx * s + dy * c
            t0, t1 = -1e9, 1e9
            for o, d, h in ((ox, ldx, hx), (oy, ldy, hy)):
                if abs(d) < 1e-9:
                    if abs(o) > h:
                        t0, t1 = 1e9, -1e9
                    continue
                ta, tb = (-h - o) / d, (h - o) / d
                if ta > tb:
                    ta, tb = tb, ta
                t0, t1 = max(t0, ta), min(t1, tb)
            if t0 <= t1 and 0.0 <= t0 < best:
                best = t0
        for wnx, wny, wc in ((-1, 0, 0.0), (1, 0, H.FIELD[0]), (0, -1, 0.0),
                             (0, 1, H.FIELD[1])):
            den = dx * wnx + dy * wny
            if abs(den) < 1e-9:
                continue
            tt = (wc - (rb.x * wnx + rb.y * wny)) / den
            if 0.02 < tt < best:
                best = tt
        out.append([round(best, 3), round(a, 3)])
    return out


def camera_view(world):
    """What the QR camera sees right now: nearest rack inside the cone, plus its plate."""
    rb = world.robot
    cx = rb.x + CAM_FWD * math.cos(rb.yaw)
    cy = rb.y + CAM_FWD * math.sin(rb.yaw)
    best = None
    for k, r in world.racks.items():
        if k == getattr(world, 'attached', None) and world.lifted:
            continue
        dx, dy = r['x'] - cx, r['y'] - cy
        d = math.hypot(dx, dy)
        if d > CAM_RANGE:
            continue
        bearing = math.atan2(dy, dx) - rb.yaw
        bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
        if abs(bearing) > CAM_HALF_ANGLE:
            continue
        if best is None or d < best['dist']:
            best = {'rack': k, 'dist': round(d, 3), 'bearing': round(bearing, 3),
                    'text': 'RACK%s_4X6M' % k,
                    'blind': k in (getattr(world, 'blind', None) or set())}
    return best


def publish(img, t):
    buf = io.BytesIO()
    img.convert('RGB').save(buf, 'JPEG', quality=82)
    with LOCK:
        FRAME['jpeg'] = buf.getvalue()
        FRAME['n'] += 1
        FRAME['at'] = t
        STATUS['frames'] += 1
        LOCK.notify_all()


def publish_jpeg(data, t):
    """Same hand-off as publish(), for JPEG that is already encoded (the Pi camera)."""
    with LOCK:
        FRAME['jpeg'] = data
        FRAME['n'] += 1
        FRAME['at'] = t
        STATUS['frames'] += 1
        LOCK.notify_all()


MAP_W, MAP_H, MAP_PAD, MAP_TOP = 900, 646, 26, 40
# /odom starts at (0, 0) wherever the robot happened to be, facing +x by definition; the
# bench start is (2.72, 1.00) facing the destination (-x). Placing and turning the odom
# frame onto that is all this is -- it is not a localisation.
REAL_ORIGIN = (0.0, 0.0)
REAL_YAW = 0.0

# The course as the organisers draw it ("QR Code and Gamefield.pdf", all mm): field
# 3020 x 2000, destination x 0..800 y 300..1700, start zone x 2420..3020 y 600..1400,
# racks 150 x 140 with centres A (1275, 1580) B (1825, 510) C (1925, 1720) D (1325, 200).
# These are NOT the bench's own nominal values (that frame labels the stands differently);
# this map is meant to be read against the organisers' drawing.
RACK_LEG_DX, RACK_LEG_DY = 0.055, 0.151   # leg centres inside the 0.14 x 0.35 frame

# The car, measured off the CAD (models/7503car): base plate 200 x 138 x 42 mm, four
# mecanum wheels d65 x 35 mm on axles at x = +-82 mm, y = +-79.5 mm.  That makes the
# rolling footprint 229 x 194 mm -- 1/13 of the field's length.  Drawing the wheels is
# what makes the plot readable: a bare white rectangle reads as "some box", four wheels
# sticking out of the sides read as "the car".
WHEEL_LX, WHEEL_LY = 0.082, 0.0795
WHEEL_R, WHEEL_W = 0.0325, 0.035
PLATE_HX, PLATE_HY = 0.100, 0.069          # base plate 200 x 138 mm, half sizes
COURSE_RACKS = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
                'C': (1.314, 1.695), 'D': (1.922, 0.368)}
# The posts are on the floor as the operator sees them on the bench:
# START at the top-left corner of the blue mat, END at the bottom-left corner
# of the green destination mat (top = low x, left = high y in this projection).
START_POST = (2.46, 0.64)
END_POST = (0.76, 0.34)


FIELD_W = R.PANEL_X
FIELD_H = R.Y0 + int(H.FIELD[1] * R.SCALE) + 8
BASE = {'field': None}


def _field_base():
    """Static part of the course (zones, plates, racks) drawn once by the same code the
    mission videos use -- the car in the dummy snapshot sits off the canvas."""
    if BASE['field'] is None:
        snap = {'t': 0.0, 'robot': (9.0, 9.0, 0.0),
                'racks': {k: (v[0], v[1], math.pi) for k, v in COURSE_RACKS.items()},
                'held': None, 'state': 'REAL', 'score': 0, 'delivered': 0,
                'collisions': {'wall': 0, 'rack': 0}, 'goal': None, 'reason': '',
                'blind': set(), 'log': [], 'delivered_letters': [], 'trail': []}
        H.START_PLATE, H.END_PLATE = START_POST, END_POST
        BASE['field'] = (R.draw_frame(snap, 'real', 180).convert('RGB')
                         .crop((0, 0, FIELD_W, FIELD_H)))
    return BASE['field']


MAP_S = 330.0                      # px per metre
MAP_PAD = 26
MAP_W = int(H.FIELD[1] * MAP_S) + 2 * MAP_PAD          # 2.00 m across
MAP_H = int(H.FIELD[0] * MAP_S) + 2 * MAP_PAD          # 3.02 m down
MAP_TOP = 30


def _sorted_draw(d):
    """Box-order agnostic ImageDraw: the map is drawn as a proper top view
    (x right, y up), so callers passing (max, min) would raise 'x1 >= x0'."""
    for name in ('rectangle', 'ellipse', 'rounded_rectangle'):
        fn = getattr(d, name)

        def wrap(xy, _fn=fn, **kw):
            if len(xy) == 4:
                x0, y0, x1, y1 = xy
                xy = [min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)]
            return _fn(xy, **kw)

        setattr(d, name, wrap)
    return d

def mx(y):
    """field y -> pixel x. The plan is drawn the way the operator stands at the start:
    destination at the top, start mat at the bottom, so field x runs down the page and
    field +y runs to the right.  The rack coordinates were re-measured against the room
    (the handout is a mirror of it), which is why this is plain +y and the picture still
    looks exactly like the sheet."""
    return MAP_PAD + y * MAP_S


def my(x):
    return MAP_PAD + x * MAP_S


def _font(size, bold=False):
    try:
        from PIL import ImageFont
        return ImageFont.truetype('C:/Windows/Fonts/consola%s.ttf'
                                  % ('b' if bold else ''), size)
    except Exception:
        from PIL import ImageFont
        return ImageFont.load_default()


def draw_course(d, W=2, letters=True):
    """Zones, racks and QR posts, straight out of the organisers' plan."""
    P = (222, 219, 210)
    d.rectangle([mx(H.FIELD[1]), my(0.0), mx(0.0), my(H.FIELD[0])], fill=P,
                outline=(96, 72, 46), width=W + 5)
    # A 0.5 m grid, so the scale can be checked with a ruler against the real field:
    # 0.5 m is exactly 165 px here, and the car (0.23 m) is 75 px long.
    step = 0.5
    n = 1
    while n * step < H.FIELD[1] - 1e-6:
        y = n * step
        for seg in range(0, int(H.FIELD[0] / 0.10)):
            x0 = seg * 0.10
            d.line([(mx(y), my(x0)), (mx(y), my(x0 + 0.04))], fill=(198, 194, 182))
        n += 1
    n = 1
    while n * step < H.FIELD[0] - 1e-6:
        x = n * step
        for seg in range(0, int(H.FIELD[1] / 0.10)):
            y0 = seg * 0.10
            d.line([(mx(y0), my(x)), (mx(y0 + 0.04), my(x))], fill=(198, 194, 182))
        n += 1
    d.rectangle([mx(1.70), my(0.00), mx(0.30), my(0.80)], fill=(196, 226, 186),
                outline=(150, 178, 148))
    d.rectangle([mx(1.40), my(2.42), mx(0.60), my(3.02)], fill=(186, 210, 238),
                outline=(148, 170, 200))
    d.text((mx(1.00) + 6, my(0.52) - 6), 'DESTINATION', fill=(70, 110, 74),
           font=_font(13, True))
    d.text((mx(1.00) + 6, my(2.72) - 6), 'START', fill=(60, 90, 130),
           font=_font(13, True))

    for k, (cx, cy) in COURSE_RACKS.items():
        x0, x1 = mx(cy + 0.175), mx(cy - 0.175)
        y0, y1 = my(cx - 0.070), my(cx + 0.070)
        # The rack is a 0.14 x 0.35 frame standing on four 24 mm legs, not a solid
        # block: drawing it solid made every route that clears it by 5 cm look like a
        # crash.  So: hatched body (the organisers' plan hatches it too, which is what
        # makes the size readable), outline, and the four legs filled.
        d.rectangle([x0, y0, x1, y1], fill=(214, 178, 120, 70),
                    outline=(150, 110, 40, 160), width=W)
        step = 9
        h = y1 - y0
        w = x1 - x0
        t = -h
        while t < w:
            ya = y0 + max(0.0, -t)                 # clipped to the left edge
            yb = y1 - max(0.0, t + h - w)          # clipped to the right edge
            if yb > ya:
                d.line([(x0 + t + (ya - y0), ya), (x0 + t + (yb - y0), yb)],
                       fill=(176, 138, 76, 80))
            t += step
        for lx in (cx - RACK_LEG_DX, cx + RACK_LEG_DX):
            for ly in (cy - RACK_LEG_DY, cy + RACK_LEG_DY):
                d.rectangle([mx(ly + 0.012), my(lx - 0.012),
                             mx(ly - 0.012), my(lx + 0.012)], fill=(150, 110, 40))
        if letters:
            d.text(((x0 + x1) / 2 - 5, (y0 + y1) / 2 - 7), k, fill=(120, 88, 30),
                   font=_font(14, True))

    for name, (px_, py_), col in (('START QR', START_POST, (245, 245, 245)),
                                  ('END QR', END_POST, (250, 210, 210))):
        x_, y_ = mx(py_), my(px_)
        d.rectangle([x_ - 7, y_ - 7, x_ + 7, y_ + 7], fill=col, outline=(40, 40, 40))
        d.text((x_ + 10, y_ - 6), name, fill=(70, 74, 82), font=_font(12))


def draw_scale(d):
    """A 0.50 m ruler inside the field, so nobody has to guess the scale."""
    x = 2.93                     # corner below the start mat, on bare floor

    def bar(y0, y1):
        lo, hi = sorted([mx(y0), mx(y1)])
        return [lo, my(x - 0.010), hi, my(x + 0.010)]

    d.rectangle(bar(0.10, 0.60), fill=(70, 70, 78))
    for t in (0.10, 0.35, 0.60):
        lo, hi = sorted([mx(t - 0.006), mx(t + 0.006)])
        d.rectangle([lo, my(x - 0.016), hi, my(x + 0.016)], fill=(40, 40, 46))
    d.text((mx(0.35) - 22, my(x) - 26), '0.50 m', fill=(70, 70, 78), font=_font(11, True))


def _rack_clearance(px, py, pyaw, servo):
    """Smallest gap between the chassis (or the carried rack) and a standing rack."""
    lifted = servo is not None and servo < -40.0
    off = 0.074 if lifted else 0.0
    bx, by = px + off * math.cos(pyaw), py + off * math.sin(pyaw)
    hx, hy = (0.07, 0.175) if lifted else (H.CHASSIS_HX, H.CHASSIS_HY)
    c, sn = math.cos(pyaw), math.sin(pyaw)
    pts = [(bx + c * dx - sn * dy, by + sn * dx + c * dy)
           for dx in (-hx, 0.0, hx) for dy in (-hy, 0.0, hy)]
    best, who = 9.9, None
    for k, (cx, cy) in COURSE_RACKS.items():
        for qx, qy in pts:
            gx = max(abs(qx - cx) - RACK_LEG_DX, 0.0)
            gy = max(abs(qy - cy) - RACK_LEG_DY, 0.0)
            dd = math.hypot(gx, gy)
            if dd < best:
                best, who = dd, k
    return best, who


MAP_CACHE = {'t': 0.0, 'img': None}


def real_map(pose, trail, scan, servo, extra=''):
    """Show the field as the Pi draws it.

    The handout picture is a mirror of the room and is a quarter turn round, so
    every pose drawn on it looked wrong even when the wheels were right.  The Pi
    now renders a plain top view in field coordinates at /map.png, together with
    the lidar's own pose -- so this panel simply relays that picture.  The old
    drawing stays as real_map_course() for the cases where the Pi cannot be
    reached at all.
    """
    import io
    import urllib.request
    from PIL import Image
    host = REAL.get('host')
    port = REAL.get('port') or 8097
    if host:
        url = 'http://%s:%s/map.png' % (host, port)
        try:
            with urllib.request.urlopen(url, timeout=1.5) as resp:
                raw = resp.read()
            im = Image.open(io.BytesIO(raw)).convert('RGB')
            MAP_CACHE['img'] = im
            MAP_CACHE['t'] = time.time()
            return im
        except Exception:
            if MAP_CACHE.get('img') is not None and time.time() - MAP_CACHE['t'] < 5.0:
                return MAP_CACHE['img']
            from PIL import Image as _I, ImageDraw as _D
            out = _I.new('RGB', (MAP_W, MAP_H + MAP_TOP + 26), (14, 17, 22))
            _D.Draw(out).text((16, MAP_H // 2), 'no /map.png from %s:%s' % (host, port),
                              fill=(230, 120, 120))
            return out
    return real_map_course(pose, trail, scan, servo, extra)


def real_map_course(pose, trail, scan, servo, extra=''):
    """The course as the operator sees it, with the robot's own telemetry on top."""
    from PIL import Image, ImageDraw
    # Measured on the bench: a strafe-left command really moves the car to its left,
    # but the handout picture is the mirror image of the field, so the robot was drawn
    # going right.  Mirror the pose (and the trail and the scan below) onto the picture
    # -- the rack boxes stay where the handout puts them and the planner keeps the raw
    # ROS coordinates.
    rx = (pose[0] + REAL_ORIGIN[0]) if pose else REAL_ORIGIN[0]
    ry = (pose[1] + REAL_ORIGIN[1]) if pose else REAL_ORIGIN[1]
    ryaw = (pose[2] + REAL_YAW) if pose else math.pi
    # Same mapping as the racks and the zones: this picture is a mirror of the
    # room (the handout is), so a strafe reads reversed on it -- but the robot has
    # to sit on the rack it is actually docking, or the drawn route is meaningless.
    px, py, pyaw = rx, ry, ryaw

    out = Image.new('RGB', (MAP_W, MAP_H + MAP_TOP + 26), (14, 17, 22))
    field = Image.new('RGB', (MAP_W, MAP_H), (222, 219, 210))
    d = _sorted_draw(ImageDraw.Draw(field, 'RGBA'))
    draw_course(d)
    draw_scale(d)
    out.paste(field, (0, MAP_TOP))
    d = _sorted_draw(ImageDraw.Draw(out, 'RGBA'))

    cone = [(mx(py), my(px))]
    for a in (pyaw - CAM_HALF_ANGLE, pyaw + CAM_HALF_ANGLE):
        cone.append((mx(py + CAM_RANGE * math.sin(a)), my(px + CAM_RANGE * math.cos(a))))
    d.polygon(cone, fill=(255, 226, 120, 60))

    if trail:
        pts = [(mx(y + REAL_ORIGIN[1]), my(x + REAL_ORIGIN[0]))
               for x, y in trail]
        n = len(pts)
        if n > 1:
            # fade with age so the newest leg stands out instead of four trips
            # piling into one blue knot.
            step = max(1, n // 120)
            for i in range(0, n - 1, step):
                j = min(n - 1, i + step)
                age = 1.0 - (j / float(n))
                col = (int(70 + 150 * age), int(110 + 110 * age), int(190 + 60 * age),
                       int(90 + 150 * age))
                d.line([pts[i], pts[j]], fill=col, width=2 if age > 0.6 else 1)

    for rho, th in scan or []:
        if rho < 0.02 or rho > LIDAR_RANGE:
            continue
        wx = px + rho * math.cos(pyaw + th)
        wy = py + rho * math.sin(pyaw + th)
        if not (0.0 <= wx <= H.FIELD[0] and 0.0 <= wy <= H.FIELD[1]):
            continue
        cx, cy = mx(wy), my(wx) + MAP_TOP
        if rho < 0.15:
            d.ellipse([cx - 2.6, cy - 2.6, cx + 2.6, cy + 2.6], fill=(205, 70, 55))
        else:
            d.ellipse([cx - 1.8, cy - 1.8, cx + 1.8, cy + 1.8], fill=(40, 150, 100))

    c, sn = math.cos(pyaw), math.sin(pyaw)
    # The body is the CAD base plate (200 x 138 mm), not the collision footprint: the
    # planner inflates to 229 x 194 mm so it never clips a wheel on a rack leg, but a
    # plot that draws the inflated box makes the car look like a solid brick with no
    # wheels.  Plate + four wheels is what the machine looks like from above.
    hx, hy = PLATE_HX, PLATE_HY
    # Four mecanum wheels first, so they are seen sticking out of the body's two sides.
    for wx_, wy_ in ((WHEEL_LX, WHEEL_LY), (WHEEL_LX, -WHEEL_LY),
                     (-WHEEL_LX, WHEEL_LY), (-WHEEL_LX, -WHEEL_LY)):
        gx, gy = px + c * wx_ - sn * wy_, py + sn * wx_ + c * wy_
        wc = [(mx(gy + sn * dx + c * dy), my(gx + c * dx - sn * dy) + MAP_TOP)
              for dx, dy in ((WHEEL_R, WHEEL_W / 2), (-WHEEL_R, WHEEL_W / 2),
                             (-WHEEL_R, -WHEEL_W / 2), (WHEEL_R, -WHEEL_W / 2))]
        d.polygon(wc, fill=(58, 58, 64), outline=(20, 20, 24))
    # The dry-run odometry integrates every /cmd_vel, so the pose walks off the field
    # after four deliveries.  Draw the body at the field edge and say where it really is,
    # instead of silently dropping the robot off the canvas.
    off = not (0.0 <= px <= H.FIELD[0] and 0.0 <= py <= H.FIELD[1])
    fx = min(max(px, 0.08), H.FIELD[0] - 0.08)
    fy = min(max(py, 0.08), H.FIELD[1] - 0.08)
    if off:
        px, py = fx, fy
    corners = [(mx(py + sn * dx + c * dy), my(px + c * dx - sn * dy) + MAP_TOP)
               for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
    d.polygon(corners, fill=(250, 250, 250), outline=(35, 35, 35))
    d.line([(mx(py), my(px) + MAP_TOP),
            (mx(py + 0.16 * sn), my(px + 0.16 * c) + MAP_TOP)], fill=(30, 30, 30), width=3)
    d.ellipse([mx(py) - 3, my(px) + MAP_TOP - 3, mx(py) + 3, my(px) + MAP_TOP + 3],
              fill=(224, 72, 60))
    if off:
        d.text((mx(py) + 8, my(px) + MAP_TOP + 8),
               'ROBOT OFF THE FIELD x %+0.2f y %+0.2f (dry-run odom)' % (rx, ry)
               if pose else 'ROBOT OFF THE FIELD',
               fill=(224, 72, 60), font=_font(12, True))

    clear, near = _rack_clearance(rx, ry, ryaw, servo)
    # the header is the robot's own frame; only the drawing is mirrored onto the picture
    d.text((8, 4), 'x %+0.2f  y %+0.2f  yaw %+0.0f deg  body-to-rack %+0.3f m'
           % (rx, ry, math.degrees(ryaw) % 360.0, clear), fill=(215, 221, 232), font=_font(12))
    if near:
        d.text((360, 4), 'tightest %s' % near, fill=(176, 132, 52), font=_font(12))
    d.text((8, 17), 'S1 %+0.0f deg' % (servo if servo is not None else 0),
           fill=(215, 221, 232), font=_font(12))
    if extra:
        d.text((200, 17), extra, fill=(140, 152, 168), font=_font(12))
    d.text((8, MAP_H + MAP_TOP + 8),
           'destination at the top, start mat at the bottom · blue = /odom trail · '
           'green = /scan inside the field', fill=(120, 132, 148), font=_font(12))
    return out


def real_post(action, body):
    """Forward one teleop command to the Pi and return its JSON answer."""
    import urllib.request
    base = 'http://%s:%d' % (REAL['host'], REAL['port'])
    if action == 'drive':
        url, payload = base + '/drive', {'vx': body.get('vx', 0.0),
                                         'vy': body.get('vy', 0.0),
                                         'wz': body.get('wz', 0.0)}
    elif action == 'home':
        url, payload = base + '/home', {}
    elif action == 'mission':
        url, payload = base + '/mission', {}
    elif action == 'axis':
        url, payload = base + '/axis', {'name': body.get('name', ''),
                                        'on': bool(body.get('on'))}
    else:
        url, payload = base + '/lift', {'cmd': body.get('cmd', '')}
    try:
        req = urllib.request.Request(url, data=json.dumps(payload).encode(),
                                     headers={'Content-Type': 'application/json'})
        # switching a parameter goes through the ros2 daemon and is slow
        return urllib.request.urlopen(req, timeout=30 if action == 'axis' else 2).read()
    except Exception as exc:                      # noqa: BLE001 - report, never crash the page
        return json.dumps({'ok': False, 'reason': str(exc)}).encode()


def cam_pump(base):
    """Pull the Pi camera as fast as it can give it, independent of the map render."""
    import urllib.request
    while True:
        if not CAM_WANT['on']:
            time.sleep(0.25)
            continue
        try:
            jpeg = urllib.request.urlopen(base + '/cam.jpg', timeout=3).read()
        except Exception:
            time.sleep(0.3)
            continue
        with LOCK:
            CAM['jpeg'] = jpeg
            CAM['n'] += 1
            LOCK.notify_all()
        time.sleep(0.05)


def real_loop(host, port):
    """Mirror the robot: the Pi's camera frames + telemetry into the same page.

    The Pi runs tools/real_feed.py (8097) next to robot_bringup, so everything the
    four cards show here is measured on the robot, not modelled.
    """
    import urllib.request
    base = 'http://%s:%d' % (host, port)
    t0 = time.time()
    prev = time.time()
    bad = 0
    trail = []
    with LOCK:
        STATUS['phase'] = 'real'
        STATUS['order'] = 'REAL %s' % base
        STATUS['pad'] = None
        STATUS['seed'] = None
        STATUS['speed'] = 1.0
    threading.Thread(target=cam_pump, args=(base,), daemon=True).start()
    while True:
        now = time.time()
        try:
            tele = json.loads(urllib.request.urlopen(base + '/telemetry.json', timeout=3).read())
            bad = 0
        except Exception as exc:                        # keep the page alive, say why
            bad += 1
            with LOCK:
                STATUS['reason'] = 'pi: %s' % str(exc)[:110]
                STATUS['phase'] = 'real (no signal)'
            time.sleep(min(2.0, 0.4 * bad))
            continue

        odom = tele.get('odom') or {}
        # Wheels come from the chassis' own encoder stream when there is one:
        # on the table the pose is faked, so /odom says nothing about the motors.
        raw = tele.get('raw') or odom
        vx, vy, wz = raw.get('vx', 0.0), raw.get('vy', 0.0), raw.get('wz', 0.0)
        lift = (tele.get('lift') or '').strip().lower()
        target = SERVO_UP if lift.startswith('up') else SERVO_DOWN
        dt = max(0.0, now - prev)
        prev = now
        step = SERVO_RATE * dt
        if SERVO['deg'] < target:
            SERVO['deg'] = min(target, SERVO['deg'] + step)
        elif SERVO['deg'] > target:
            SERVO['deg'] = max(target, SERVO['deg'] - step)
        qr = (tele.get('qr') or '').strip()
        cam = None
        if qr:
            cam = dict(rack=(qr.split('_')[0].replace('RACK', '') or '?'),
                       dist=0.0, bearing=0.0, text=qr, blind=False)
        with LOCK:
            STATUS.update(
                phase='real',
                t=round(now - t0, 2),
                state=(lift or 'idle').upper()[:12],
                score=0, delivered=0, carrying=None,
                collisions={'wall': 0, 'rack': 0},
                reason='',
                gap=None, gap_rack=None,
                ms_frame=round(dt * 1000.0, 1),
                hw=dict(vx=round(vx, 3), vy=round(vy, 3), wz=round(wz, 3),
                        servo=round(SERVO['deg'], 1), lifted=lift.startswith('up'),
                        wheels=[round(w, 3) for w in chassis_wheels(vx, vy, wz)]),
                scan=tele.get('scan') or [],
                cam=cam,
                real=dict(rates=tele.get('rates') or {}, ages=tele.get('ages') or {},
                          jpeg_bytes=tele.get('jpeg_bytes') or (len(CAM['jpeg']) if CAM['jpeg'] else 0)),
            )
            t_now = STATUS['t']
            scan_now = list(STATUS['scan'])
        pose = (odom.get('x', 0.0) + ORIGIN[0], odom.get('y', 0.0) + ORIGIN[1],
                odom.get('yaw', 0.0) + ORIGIN[2])
        if pose[0] or pose[1] or pose[2]:
            # a restart puts /odom back on the start pose: that jump is not motion, so
            # drop the old run instead of drawing a 3 m spike across the field.
            if trail and (abs(trail[-1][0] - pose[0]) + abs(trail[-1][1] - pose[1])) > 0.30:
                del trail[:]
            if not trail or abs(trail[-1][0] - pose[0]) + abs(trail[-1][1] - pose[1]) > 0.004:
                trail.append((pose[0], pose[1]))
                del trail[:-900]
        rates = tele.get('rates') or {}
        extra = 'real: /odom %.0f Hz  /scan %.0f Hz  /camera %.0f Hz   wheels %s' % (
            rates.get('odom', 0), rates.get('scan', 0), rates.get('cam', 0),
            ' '.join('%+.2f' % w for w in chassis_wheels(vx, vy, wz)))
        mi = tele.get('mission') or {}
        if mi.get('state'):
            extra = 'MISSION %s  score %s   |   %s' % (mi['state'], mi.get('score'), extra)
        publish(real_map(pose, trail, scan_now, SERVO['deg'], extra), t_now)
        time.sleep(0.03)

def snapshot(world, trail, fps):
    """The dict render_mission.draw_frame expects, read straight off the live world."""
    racks = {k: (v['x'], v['y'], v['yaw']) for k, v in world.racks.items()}
    held = world.attached if world.lifted else None
    gap, near = 9.9, None
    if held and held in racks:
        hx, hy, _ = racks[held]
        for k, (rx, ry, _) in racks.items():            # plate box vs rack box, in metres
            if k == held:
                continue
            d = max(abs(hx - rx) - 0.145, abs(hy - ry) - 0.355)
            if d < gap:
                gap, near = d, k
    return dict(
        t=world.t,
        robot=(world.robot.x, world.robot.y, world.robot.yaw),
        racks=racks,
        held=held,
        state=getattr(world.gm, '_state', None),
        score=5 * len(world.racks_in_zone()),
        delivered=len(world.racks_in_zone()),
        delivered_letters=sorted(world.racks_in_zone()),
        collisions=dict(world.collisions),
        goal=(world.pending_nav['goal'] if world.pending_nav else None),
        reason=world.done_reason,
        blind=set(),
        log=list(world.logs[-9:]),
        trail=list(trail),
        plate_gap=(gap, near),
    )


def badge(img, text, colour):
    d = ImageDraw.Draw(img, 'RGBA')
    f = R.font(12, bold=True)
    w = d.textlength(text, font=f) + 16
    d.rectangle([R.X0 + 8, 8, R.X0 + 8 + w, 30], fill=colour)
    d.text((R.X0 + 16, 14), text, font=f, fill=(255, 255, 255, 255))


def footer_relabel(img, text):
    """The stock renderer signs off with '3x video'; a live stream has to say otherwise."""
    d = ImageDraw.Draw(img, 'RGBA')
    d.rectangle([R.X0 + 2, R.H_CANVAS - 19, R.X0 + 742, R.H_CANVAS - 1],
                fill=(250, 250, 248, 255))
    d.text((R.X0 + 4, R.H_CANVAS - 14), text, font=R.font(11), fill=(150, 150, 148))


def plate_overlay(img, snap):
    """Draw the 0.15 x 0.36 plate the rack actually carries, and its live gap.

    The whole point of the pad discussion is a number nobody can see on the video, so put
    the box and the gap on the picture: dashed box = plate outline, red text = the clearance
    to the nearest rack still standing.
    """
    held = snap.get('held')
    gap, near = snap.get('plate_gap') or (9.9, None)
    if not held or not near:
        return
    d = ImageDraw.Draw(img, 'RGBA')
    rx, ry, _ = snap['racks'][held]
    x0, y0 = R.sx(rx - 0.075), R.sy(ry + 0.180)
    x1, y1 = R.sx(rx + 0.075), R.sy(ry - 0.180)
    step = 7
    for x in range(int(x0), int(x1), step * 2):
        d.line([x, y0, min(x + step, x1), y0], fill=(30, 90, 150, 230), width=2)
        d.line([x, y1, min(x + step, x1), y1], fill=(30, 90, 150, 230), width=2)
    for y in range(int(y0), int(y1), step * 2):
        d.line([x0, y, x0, min(y + step, y1)], fill=(30, 90, 150, 230), width=2)
        d.line([x1, y, x1, min(y + step, y1)], fill=(30, 90, 150, 230), width=2)
    label = 'plate gap %+0.3f m -> %s' % (gap, near)
    f = R.font(12, bold=True)
    tw = d.textlength(label, font=f)
    d.rectangle([x1 + 8, y0 - 2, x1 + 16 + tw, y0 + 16], fill=(255, 255, 255, 220))
    d.text((x1 + 12, y0), label, font=f, fill=(176, 42, 42, 255))


def held_overlay(img, snap):
    """Redraw the carried rack on top of the robot: stock draw_frame paints racks first,
    so the chassis hides the upper half and the rack looks like it shrank."""
    held = snap.get('held')
    if not held:
        return
    d = ImageDraw.Draw(img, 'RGBA')
    rx, ry, _ = snap['racks'][held]
    hw, hh = 0.07 * R.SCALE, 0.175 * R.SCALE
    cx, cy = R.sx(rx), R.sy(ry)
    d.rectangle([cx - hw, cy - hh, cx + hw, cy + hh], outline=(196, 96, 26, 235), width=3)
    for ex in (-hw, hw):
        for ey in (-hh, hh):
            d.ellipse([cx + ex - 4, cy + ey - 4, cx + ex + 4, cy + ey + 4],
                      fill=(196, 96, 26, 235))
    f = R.font(11, bold=True)
    d.text((cx, cy - hh - 8), 'LIFTED %s' % held, font=f, fill=(180, 70, 20, 255), anchor='mm')


def history_overlay(img, legs):
    """Past legs in faint grey: the current leg stays the only loud line on the field."""
    if not legs:
        return
    d = ImageDraw.Draw(img, 'RGBA')
    for points in legs:
        if len(points) < 2:
            continue
        d.line([(R.sx(x), R.sy(y)) for x, y in points], fill=(150, 156, 168, 90), width=2)


def mission(seed, pad, order, fps, speed):
    """Run one full mission, publishing a frame every 1/fps seconds of sim time."""
    H.PATH_PAD = pad
    params = H.load_params(R.PARAMS)
    params['rack_order'] = order
    trail = []
    legs = []
    orig = H.World.step
    start = [None]
    last = [-1e9]
    last_goal = [None]
    pose0 = [None]
    MV = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}

    def step(self, dt):
        orig(self, dt)
        rb = self.robot
        if pose0[0] is not None and dt > 0:            # the node drives kinematically:
            px, py, pyaw = pose0[0]                   # rb.v stays 0, so measure the motion
            dx, dy = rb.x - px, rb.y - py
            c, s = math.cos(pyaw), math.sin(pyaw)
            dyaw = (rb.yaw - pyaw + math.pi) % (2 * math.pi) - math.pi
            k = 0.35                                  # first-order filter: wheels, not steps
            MV['vx'] += k * ((dx * c + dy * s) / dt - MV['vx'])
            MV['vy'] += k * ((-dx * s + dy * c) / dt - MV['vy'])
            MV['wz'] += k * (dyaw / dt - MV['wz'])
        pose0[0] = (rb.x, rb.y, rb.yaw)
        if start[0] is None:
            start[0] = time.time()
        tgt = SERVO_UP if self.lifted else SERVO_DOWN
        step_deg = SERVO_RATE * dt
        SERVO['deg'] += max(-step_deg, min(step_deg, tgt - SERVO['deg']))
        goal = self.pending_nav['goal'] if self.pending_nav else None
        if goal is not None:
            prev = last_goal[0]
            if prev is not None and math.dist(goal[:2], prev[:2]) > 0.05:
                if len(trail) > 1:                    # a new nav command: close the leg
                    legs.append(list(trail))
                del trail[:]
            last_goal[0] = goal
        trail.append((self.robot.x, self.robot.y))
        if speed > 0:                                  # keep wall clock == mission clock
            target = start[0] + self.t / speed
            gap = target - time.time()
            if gap > 0:
                time.sleep(gap)
        while CTRL['pause']:                           # pause: clock stops with the world
            time.sleep(0.05)
            start[0] += 0.05
        if CTRL['abort']:
            raise Aborted()
        if self.t - last[0] >= 1.0 / fps:
            last[0] = self.t
            t0 = time.time()
            snap = snapshot(self, trail, fps)
            img = R.draw_frame(snap, 'nominal', self.t or 0.001)
            history_overlay(img, legs)
            held_overlay(img, snap)
            plate_overlay(img, snap)
            badge(img, 'LIVE  %.1fx  pad %.3f' % (speed, pad), (176, 42, 42))
            footer_relabel(img, 'live %.1fx, seed %d, order %s, pad %.3f  ·  '
                                'real game_manager_node.py, fake ROS/Nav2/camera'
                           % (speed, seed, order, pad))
            publish(img, self.t)
            with LOCK:
                STATUS.update(t=self.t, state=snap['state'], score=snap['score'],
                              delivered=snap['delivered'], carrying=snap['held'],
                              collisions=dict(snap['collisions']),
                              gap=snap['plate_gap'][0], gap_rack=snap['plate_gap'][1],
                              ms_frame=(time.time() - t0) * 1000.0,
                              hw=dict(vx=round(MV['vx'], 3), vy=round(MV['vy'], 3),
                                      wz=round(MV['wz'], 3), servo=round(SERVO['deg'], 1),
                                      wheels=[round(v, 3) for v in
                                              wheel_speeds(MV['vx'], MV['vy'],
                                                           MV['wz'])],
                                      lifted=bool(self.lifted)),
                              scan=lidar_scan(self), cam=camera_view(self))

    H.World.step = step
    with LOCK:
        STATUS.update(phase='running', pad=pad, order=order, seed=seed, speed=speed,
                      fps=fps, reason='', t=0.0, score=0, delivered=0, carrying=None,
                      collisions={'wall': 0, 'rack': 0})
    try:
        world, gm = H.run_game(lambda: H.load_node_module(None, H.GM_SRC), params, TRUE,
                               seed=seed)
    except Aborted:
        with LOCK:
            STATUS.update(phase='aborted', reason='aborted by operator')
        return
    finally:
        H.World.step = orig
    snap = snapshot(world, trail, fps)
    img = R.draw_frame(snap, 'nominal', world.t)
    badge(img, 'FINISHED  %.1f s  %d/4  collisions %d/%d'
          % (world.t, snap['delivered'], world.collisions['wall'], world.collisions['rack']),
          (32, 108, 64))
    footer_relabel(img, 'mission end, seed %d, order %s, pad %.3f  ·  '
                        'real game_manager_node.py, fake ROS/Nav2/camera'
                   % (seed, order, pad))
    publish(img, world.t)
    with LOCK:
        STATUS.update(phase='finished', t=world.t, state=snap['state'], score=snap['score'],
                      delivered=snap['delivered'], carrying=snap['held'],
                      collisions=dict(snap['collisions']), reason=world.done_reason or '')


def home_step(x, y, yaw, tx, ty, tyaw):
    """One tick of the homing controller: (vx, vy, wz, arrived)."""
    dx, dy = tx - x, ty - y
    ex = math.cos(yaw) * dx + math.sin(yaw) * dy
    ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
    dist = math.hypot(dx, dy)
    dyaw = (tyaw - yaw + math.pi) % (2.0 * math.pi) - math.pi
    if dist < 0.02 and abs(dyaw) < 0.08:
        return 0.0, 0.0, 0.0, True
    vx = max(-0.22, min(0.22, 0.9 * ex))
    vy = max(-0.22, min(0.22, 0.9 * ey))
    wz = max(-0.5, min(0.5, 1.6 * dyaw))
    if abs(dyaw) > 0.5:                       # square up first, then translate
        vx *= 0.2
        vy *= 0.2
    if dist < 0.06:                           # ease into the last few centimetres
        vx *= 0.45
        vy *= 0.45
    return vx, vy, wz, False


def sim_teleop(fps):
    """Drive the *simulated* chassis from the page keyboard.

    Same ROS twist convention as the real robot (serial_base hands /cmd_vel to the
    chassis already corrected), so a key that turns the real car left must turn this
    one left too.  Kept deliberately dumb: first-order lag, mecanum mixing, no missions.
    """
    params = H.load_params(R.PARAMS)
    x = float(params.get('start_x', 2.88))
    y = float(params.get('start_y', 1.00))
    yaw = float(params.get('start_yaw', math.pi))
    v = [0.0, 0.0, 0.0]
    trail = []
    last = time.time()
    with LOCK:
        STATUS.update(phase='teleop', pad=None, order='SIM', seed=None, fps=fps,
                      state='TELEOP', reason='simulated chassis, keyboard from this page')
    while True:
        now = time.time()
        dt = max(1e-3, min(0.2, now - last))
        last = now
        cmd = TELE['cmd'] if (now - TELE['t']) < TELE['deadman'] else (0.0, 0.0, 0.0)
        homing = HOME['target'] is not None and (now - TELE['t']) >= TELE['deadman']
        if homing:
            hx, hy, hyaw, arrived = home_step(x, y, yaw, *HOME['target'])
            cmd = (hx, hy, hyaw)
            if arrived:
                HOME['target'] = None
                cmd = (0.0, 0.0, 0.0)
        # The map is drawn the way the (mirrored) handout is laid out, so a
        # sideways step and a turn both read back to front on it.  Mirror the
        # keyboard input here so the cartoon moves the way the real chassis
        # does in the room; only this demo loop is affected, the mission path
        # (fake_base + game_manager) keeps plain ROS signs.
        if not homing:
            pass  # the picture is a true top view now: plain ROS signs read correctly
        a = dt / (0.2 + dt)                       # same lag the harness uses
        for i in range(3):
            v[i] += a * (cmd[i] - v[i])
        c, s = math.cos(yaw), math.sin(yaw)
        x += (v[0] * c - v[1] * s) * dt
        y += (v[0] * s + v[1] * c) * dt
        yaw = (yaw + v[2] * dt + math.pi) % (2 * math.pi) - math.pi
        if not trail or abs(trail[-1][0] - x) + abs(trail[-1][1] - y) > 0.004:
            trail.append((x, y))
            del trail[:-900]
        tgt = SERVO_UP if SERVO['want'] else SERVO_DOWN
        step_deg = SERVO_RATE * dt
        SERVO['deg'] += max(-step_deg, min(step_deg, tgt - SERVO['deg']))
        extra = 'sim: /odom %.0f Hz   wheels %s' % (
            1.0 / dt, ' '.join('%+.2f' % w for w in chassis_wheels(v[0], v[1], v[2])))
        publish(real_map((x, y, yaw), trail, [], SERVO['deg'], extra), now)
        with LOCK:
            STATUS.update(t=now % 1e5, hw=dict(vx=round(v[0], 3), vy=round(v[1], 3),
                                              wz=round(v[2], 3), servo=round(SERVO['deg'], 1),
                                              wheels=[round(w, 3) for w in
                                                      chassis_wheels(v[0], v[1], v[2])],
                                              lifted=bool(SERVO['want'])),
                          carrying=None)
        time.sleep(max(0.0, 1.0 / fps - (time.time() - now)))


def start_mission(seed, pad, order, fps, speed):
    if RUNNER['thread'] and RUNNER['thread'].is_alive():
        return False
    CTRL['abort'] = False
    CTRL['pause'] = False
    with LOCK:
        STATUS.update(phase='starting', t=0.0, score=0, delivered=0, carrying=None,
                      frames=0, gap=None, gap_rack=None, reason='',
                      collisions={'wall': 0, 'rack': 0})
    th = threading.Thread(target=mission, args=(seed, pad, order, fps, speed), daemon=True)
    RUNNER['thread'] = th
    th.start()
    return True


PAGE = """<!doctype html><meta charset=utf-8><title>DASE7503 live</title>
<style>
 body{margin:0;height:100vh;overflow:hidden;display:flex;flex-direction:column;
      background:#14181f;color:#dfe3ea;font:14px/1.5 segoe ui,system-ui}
 header{display:flex;gap:12px;align-items:center;padding:8px 14px;background:#1c222c;
        flex:0 0 auto;flex-wrap:wrap;font-size:13px}
 #dot{width:10px;height:10px;border-radius:50%;background:#5a6472}
 #dot.on{background:#e0483c;box-shadow:0 0 10px #e0483c}
 #dot.done{background:#3fae67}
 .k{color:#8d97a6} b{font-size:16px}
 main{flex:1 1 auto;min-height:0;display:flex;gap:10px;padding:8px;align-items:stretch}
 #feed{flex:1 1 auto;min-width:0;min-height:0;width:auto;height:100%;object-fit:contain;
       background:#0b0e13;border:1px solid #2b333f}
 aside{display:flex;flex-direction:column;gap:8px;width:300px;flex:0 0 300px;overflow-y:auto}
 .card{background:#1a1f27;border:1px solid #2b333f;border-radius:8px;padding:8px 10px}
 .card h2{margin:0 0 6px;font-size:12px;font-weight:600;color:#8d97a6;letter-spacing:.04em;
          text-transform:uppercase}
 #camimg{width:100%;display:none;border-radius:6px;background:#0b0e13;margin-bottom:6px}
 .hwrow{display:flex;gap:14px;align-items:center}
 .lbl{font-size:11px;color:#7d8797}
 .big{font:600 15px ui-monospace,monospace}
 svg{display:block}
</style>
<header><span id=dot></span><b id=phase>starting</b>
 <span><span class=k>t</span> <b id=t>0.0</b> s</span>
 <span><span class=k>state</span> <b id=state>-</b></span>
 <span id=s_score><span class=k>score</span> <b id=score>0</b></span>
 <span id=s_racks><span class=k>racks</span> <b id=delivered>0</b>/4</span>
 <span id=s_carry><span class=k>carrying</span> <b id=carry>-</b></span>
 <span id=s_col><span class=k>collisions</span> <b id=col>0/0</b></span>
 <span id=s_gap><span class=k>plate gap</span> <b id=gap>-</b></span>
 <span id=s_pad><span class=k>pad</span> <b id=pad>0.05</b></span>
 <span><span class=k>order</span> <b id=order>A,B,C,D</b></span>
 <span><span class=k>frames</span> <b id=nframes>0</b></span>
 <span><span class=k>ms/frame</span> <b id=msf>-</b></span>
 <span id=realhdr class=k></span></header>
<main>
 <img id=feed src="/stream.mjpg">
 <aside>
  <div class=card><h2>teleop · this laptop's keyboard</h2>
   <div class=hwrow>
    <button id=teletog onclick="teleSet(!teleOn)"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:7px 12px;border-radius:6px;font:600 13px segoe ui;cursor:pointer">TELEOP 关</button>
    <select id=telespd style="background:#20262f;color:#dfe3ea;border:1px solid #3a4553;border-radius:6px;padding:6px">
     <option value=0.15>慢 0.15</option>
     <option value=0.25 selected>中 0.25</option>
     <option value=0.35>快 0.35</option>
    </select>
   </div>
   <div class=lbl style="margin-top:6px">T 开关 · W/S 前后 · A/D 横移 · Q/E 转 · R/F 升/降 · 空格急停</div>
   <div class=hwrow style="margin-top:6px">
    <button id=invx onclick="teleFlip('x')"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">前后 正</button>
    <button id=invy onclick="teleFlip('y')"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">横移 正</button>
    <button id=invw onclick="teleFlip('w')"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">转向 正</button>
    <button id=invodom onclick="teleFlip('o')"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">图上 正</button>
   </div>      <div class=hwrow style="margin-top:6px">
    <button id=homebtn onclick="teleHome()"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">回起点</button>
   </div>
   <div class=hwrow style="margin-top:6px">
    <button id=misbtn onclick="teleMission()"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">跑整场</button>
   </div>
   <div class=big id=telecmd style="font-size:12px;margin-top:4px">v 0.00 / 0.00 · ω 0.00</div>
  </div>
  <div class=card><h2>wheels · /cmd_vel → mecanum</h2>
   <div class=hwrow>
    <svg width=150 height=150 viewBox="0 0 150 150" id=wheels></svg>
    <div>
     <div class=big id=vec>v 0.00 / 0.00 · ω 0.00</div>
     <div class=lbl style="margin-top:6px">wheel speed m/s (FL FR RL RR)</div>
     <div class=big id=ws style="font-size:12px">—</div>
     <div class=lbl style="margin-top:6px" id=servo2>servo —</div>
    </div>
   </div>
  </div>
  <div class=card><h2>lift servo S1 · −88° up / 95° down</h2>
   <div class=hwrow>
    <svg width=110 height=110 viewBox="0 0 110 110" id=servo></svg>
    <div><div class=big id=ang>—</div>
     <div class=lbl id=liftlbl>down</div></div>
   </div>
  </div>
  <div class=card><h2>lidar /scan · 3.0 m, 90 rays</h2>
   <svg width=280 height=168 viewBox="0 0 280 200" id=lidar></svg>
  </div>
  <div class=card><h2>camera · /camera/image_raw</h2>
   <div class=hwrow style="margin-bottom:4px">
    <button id=cambtn onclick="teleCam()"
            style="background:#2b333f;border:1px solid #3a4553;color:#dfe3ea;padding:5px 9px;border-radius:6px;font:600 12px segoe ui;cursor:pointer">视频 关</button>
    <span class=lbl style="margin-left:6px" id=camhint>关闭以省电</span>
   </div>
   <img id=camimg alt="real camera" style="display:none">
   <svg width=280 height=90 viewBox="0 0 280 90" id=cam style="margin-top:6px"></svg>
   <div class=big id=qr style="font-size:13px">no plate in view</div>
  </div>
 </aside>
</main>
<div class=bar id=controls>
 <button onclick="act({action:'pause'})">暂停</button>
 <button onclick="act({action:'resume'})">继续</button>
 <button class=stop onclick="act({action:'abort'})">中止</button>
 <span class=k>pad</span><input id=padin value="0.05">
 <span class=k>order</span><input id=orderin value="A,B,C,D" style="width:104px">
 <span class=k>speed</span><input id=speedin value="1.0" style="width:60px">
 <button onclick="restart()">重开</button>
</div>
<script>
const NS='http://www.w3.org/2000/svg';
function el(tag,attrs,parent){const e=document.createElementNS(NS,tag);
 for(const k in attrs)e.setAttribute(k,attrs[k]); if(parent)parent.appendChild(e); return e}
// ---------- wheels: four mecanum wheels, rollers spin with the wheel
const W=document.getElementById('wheels');
const wheelG=[], rollerG=[];
[[38,38],[112,38],[38,112],[112,112]].forEach(([cx,cy],i)=>{
 el('circle',{cx,cy,r:26,fill:'#20262f',stroke:'#3a4553','stroke-width':2},W);
 el('circle',{cx,cy,r:8,fill:'#2b333f',stroke:'#3a4553'},W);
 const g=el('g',{},W); rollerG.push(g);
 for(let k=0;k<3;k++){
  const a=k*120*Math.PI/180;
  el('rect',{x:cx+Math.cos(a)*11-3,y:cy+Math.sin(a)*11-8,width:6,height:16,rx:2,
             fill:'#5b6b82',transform:`rotate(${k*120} ${cx+Math.cos(a)*11} ${cy+Math.sin(a)*11})`},g);
 }
 el('text',{x:cx,y:cy+40,fill:'#7d8797','font-size':9,'text-anchor':'middle'},W)
   .textContent=['FL','FR','RL','RR'][i];
 wheelG.push([cx,cy,g]);
});
// ---------- servo
const S=document.getElementById('servo');
el('circle',{cx:55,cy:55,r:34,fill:'#20262f',stroke:'#3a4553','stroke-width':2},S);
el('path',{d:'M 26 55 A 29 29 0 0 1 84 55',fill:'none',stroke:'#333c4a','stroke-width':3},S);
const arm=el('line',{x1:55,y1:55,x2:55,y2:24,stroke:'#e0b23c','stroke-width':6,
                     'stroke-linecap':'round'},S);
el('circle',{cx:55,cy:55,r:6,fill:'#e0b23c'},S);
const armText=el('text',{x:55,y:100,fill:'#8d97a6','font-size':10,'text-anchor':'middle'},S);
// ---------- lidar scope
const L=document.getElementById('lidar'), LC={x:140,y:100}, LR=88;
el('circle',{cx:LC.x,cy:LC.y,r:LR,fill:'#161b22',stroke:'#2b333f'},L);
for(const r of [29,59,88]) el('circle',{cx:LC.x,cy:LC.y,r,fill:'none',stroke:'#232a34'},L);
el('line',{x1:LC.x-LR,y1:LC.y,x2:LC.x+LR,y2:LC.y,stroke:'#232a34'},L);
el('line',{x1:LC.x,y1:LC.y-LR,x2:LC.x,y2:LC.y+LR,stroke:'#232a34'},L);
const sweep=el('line',{x1:LC.x,y1:LC.y,x2:LC.x+LR,y2:LC.y,stroke:'#59d08a','stroke-width':2,
                       'stroke-opacity':.85},L);
const hits=el('g',{},L);
el('text',{x:LC.x,y:196,fill:'#5b6b82','font-size':9,'text-anchor':'middle'},L).textContent='3 m';
// ---------- camera
const C=document.getElementById('cam');
el('rect',{x:1,y:1,width:278,height:148,rx:6,fill:'#0f1319',stroke:'#2b333f'},C);
const camBody=el('g',{},C);
const qrText=document.getElementById('qr');
// ---------- state
let hw={wheels:[0,0,0,0],servo:95,vx:0,vy:0,wz:0}, scan=[], cam=null, lastCam=null;
const wang=[0,0,0,0];
let tgt=[0,0,0,0];
const angBox=document.getElementById('ang');
let last=performance.now(), sweepA=0;
function drawWheels(){
 const now=performance.now(), dt=Math.min(0.1,(now-last)/1000); last=now;
 for(let i=0;i<4;i++){
  wang[i]+=tgt[i]/0.03244*dt;                     // rad of wheel rotation
  rollerG[i].setAttribute('transform',`rotate(${(wang[i]*57.2958).toFixed(1)} ${wheelG[i][0]} ${wheelG[i][1]})`);
 }
 sweepA=(sweepA+dt*2*Math.PI*1.2)%(2*Math.PI);    // 1.2 rev/s, MS200-ish
 const dx=Math.cos(-sweepA)*LR, dy=Math.sin(-sweepA)*LR;
 sweep.setAttribute('x2',LC.x+dx); sweep.setAttribute('y2',LC.y+dy);
 requestAnimationFrame(drawWheels);
}
requestAnimationFrame(drawWheels);
function paintScan(){
 while(hits.firstChild)hits.removeChild(hits.firstChild);
 for(const [rho,th] of scan){
  if(rho>=2.99)continue;
  const rr=rho/3.0*LR, x=LC.x+Math.cos(th)*rr, y=LC.y-Math.sin(th)*rr;
  el('circle',{cx:x.toFixed(1),cy:y.toFixed(1),r:1.7,fill:'#7fe0a8'},hits);
 }
}
function paintCam(){
 while(camBody.firstChild)camBody.removeChild(camBody.firstChild);
 el('rect',{x:1,y:1,width:278,height:148,rx:6,fill:'#0f1319',stroke:'#2b333f'},camBody);
 if(!cam){ qrText.textContent='no plate in view' + (lastCam?` · last ${lastCam.text} ${lastCam.dist.toFixed(2)} m`:''); return; }
 const w=Math.max(54,Math.min(126, 30+150*(0.62-cam.dist)));
 const x=139-w/2, y=75-w/2;
 el('rect',{x,y,width:w,height:w,fill:'#f2f0e8',stroke:cam.blind?'#b03a2e':'#2b333f','stroke-width':2},camBody);
 const s=w*0.24;
 for(const [fx,fy] of [[0,0],[1,0],[0,1]]){
  const px=x+5+fx*(w-5-s-5), py=y+5+fy*(w-5-s-5);
  el('rect',{x:px,y:py,width:s,height:s,fill:'#14171c'},camBody);
  el('rect',{x:px+s*0.28,y:py+s*0.28,width:s*0.44,height:s*0.44,fill:'#f2f0e8'},camBody);
 }
 for(let i=0;i<6;i++){                             // a few data modules, deterministic
  const gx=x+5+((i*37)%Math.max(8,w-14)), gy=y+w*0.5+((i*23)%Math.max(8,w*0.34));
  el('rect',{x:gx,y:gy,width:w*0.09,height:w*0.09,fill:'#14171c'},camBody);
 }
 if(cam.blind){
  el('line',{x1:x,y1:y,x2:x+w,y2:y+w,stroke:'#b03a2e','stroke-width':3},camBody);
  el('line',{x1:x+w,y1:y,x2:x,y2:y+w,stroke:'#b03a2e','stroke-width':3},camBody);
 } else {
  el('rect',{x:x-6,y:y-6,width:w+12,height:w+12,fill:'none',stroke:'#59d08a','stroke-width':2},camBody);
  el('text',{x:x-8,y:y-12,fill:'#59d08a','font-size':11},camBody).textContent='plate';
 }
 qrText.textContent=`${cam.text}  ${cam.dist.toFixed(2)} m  bearing ${(cam.bearing*57.3).toFixed(0)}°`;
}
async function act(body){await fetch('/control',{method:'POST',body:JSON.stringify(body)})}
// ---------- teleop: this laptop's keyboard drives the robot through the page
const teleKey={};
let teleOn=false, teleSpeed=0.25, teleAt=0;
let teleInvX=localStorage.getItem('teleInvX2')==='1';
let teleInvY=localStorage.getItem('teleInvY2')==='1';
let teleInvW=localStorage.getItem('teleInvW2')==='1';
let teleInvO=localStorage.getItem('teleInvO2')!=='0';
const teleBox=document.getElementById('telecmd');
const TELE_AXIS={x:'invert_vx', y:'invert_vy', w:'invert_wz', o:'invert_odom'};
function teleInvPaint(){
 const bx=document.getElementById('invx'), by=document.getElementById('invy'), bw=document.getElementById('invw');
 bx.textContent='前后 '+(teleInvX?'反':'正');
 by.textContent='横移 '+(teleInvY?'反':'正');
 bw.textContent='转向 '+(teleInvW?'反':'正');
 const bo=document.getElementById('invodom');
 bo.textContent='图上 '+(teleInvO?'反':'正');
 bo.style.background=teleInvO?'#4a3a12':'#2b333f';
 bx.style.background=teleInvX?'#4a3a12':'#2b333f';
 by.style.background=teleInvY?'#4a3a12':'#2b333f';
 bw.style.background=teleInvW?'#4a3a12':'#2b333f';
}
// the sign lives in serial_base, so the mission path gets the same correction
async function teleAxisSend(k){
 const on={x:teleInvX,y:teleInvY,w:teleInvW,o:teleInvO}[k];
 try{
  const r=await fetch('/control',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({action:'axis',name:TELE_AXIS[k],on:on})});
  const j=await r.json();
  document.getElementById('telecmd').textContent=TELE_AXIS[k]+' -> '+JSON.stringify(j);
 }catch(e){
  document.getElementById('telecmd').textContent='axis failed: '+e;
 }
}
function teleFlip(k){
 if(k==='o'){teleInvO=!teleInvO;localStorage.setItem('teleInvO2',teleInvO?'1':'0');}
 else if(k==='x'){teleInvX=!teleInvX;localStorage.setItem('teleInvX2',teleInvX?'1':'0');}
 else if(k==='y'){teleInvY=!teleInvY;localStorage.setItem('teleInvY2',teleInvY?'1':'0');}
 else {teleInvW=!teleInvW;localStorage.setItem('teleInvW2',teleInvW?'1':'0');}
 teleInvPaint();
 teleAxisSend(k);
 if(teleOn)teleSend(teleVec());
}
teleInvPaint();
function teleSet(on){
 teleOn=on;
 const b=document.getElementById('teletog');
 b.textContent=on?'TELEOP 开':'TELEOP 关';
 b.style.background=on?'#2f7d4b':'#2b333f';
 b.style.borderColor=on?'#3fae67':'#3a4553';
 if(!on)teleSend({vx:0,vy:0,wz:0});
}
function teleVec(){
 const v=teleSpeed; let vx=0,vy=0,wz=0;
 if(teleKey['w']||teleKey['arrowup'])vx+=v;
 if(teleKey['s']||teleKey['arrowdown'])vx-=v;
 if(teleKey['a']||teleKey['arrowleft'])vy+=v;
 if(teleKey['d']||teleKey['arrowright'])vy-=v;
 if(teleKey['q'])wz+=1.2;
 if(teleKey['e'])wz-=1.2;
 // signs live in serial_base (invert_vx/vy/wz) so the mission gets them too
 return {vx,vy,wz};
}
let camOn=false, camlive=false;
function camPaint(isReal){
 const img=document.getElementById('camimg');
 const b=document.getElementById('cambtn');
 const hint=document.getElementById('camhint');
 const real=(typeof isReal==='boolean')?isReal:camlive;
 camlive=real;
 if(!real){img.removeAttribute('src');img.style.display='none';
  if(b)b.style.display='none';if(hint)hint.textContent='仿真模式无相机';return}
 if(b)b.style.display='';
 if(camOn){img.src='/camstream.mjpg';img.style.display='block';
  if(b)b.textContent='视频 开';if(hint)hint.textContent='推流中（会增加 CPU）'}
 else{img.removeAttribute('src');img.style.display='none';
  if(b)b.textContent='视频 关';if(hint)hint.textContent='关闭以省电'}
}
function teleCam(){camOn=!camOn;camPaint();camTell()}
function camTell(){
 fetch('/control',{method:'POST',body:JSON.stringify({action:'cam',on:camOn})}).catch(()=>{});
}
async function teleSend(v){
 try{await fetch('/control',{method:'POST',body:JSON.stringify(
       {action:'drive',vx:v.vx,vy:v.vy,wz:v.wz})})}catch(e){}
 teleBox.textContent='v '+v.vx.toFixed(2)+' / '+v.vy.toFixed(2)+' · ω '+v.wz.toFixed(2);
}
async function teleMission(){
 if(camOn){camOn=false;camPaint();camTell()}   // video costs CPU; a mission needs the power headroom
 try{const r=await fetch('/control',{method:'POST',body:JSON.stringify({action:'mission'})});
     const j=await r.json();
     teleBox.textContent=j.ok?'整场启动…约 40 s 后开跑':'启动失败';
 }catch(e){teleBox.textContent='启动失败';}
}
async function teleHome(){
 try{const r=await fetch('/control',{method:'POST',body:JSON.stringify({action:'home'})});
     const j=await r.json();
     teleBox.textContent=j.ok?(j.sim?'回起点…（仿真）':'回起点…'):'回起点失败';
 }catch(e){teleBox.textContent='回起点失败';}
}
async function teleLift(word){
 try{await fetch('/control',{method:'POST',body:JSON.stringify({action:'lift',cmd:word})})}catch(e){}
 teleBox.textContent='lift '+word;
}
setInterval(()=>{
 if(!teleOn)return;
 const now=performance.now(); if(now-teleAt<110)return; teleAt=now;
 teleSend(teleVec());
},90);
addEventListener('keydown',e=>{
 const k=e.key.toLowerCase();
 if(k==='t'){teleSet(!teleOn);e.preventDefault();return}
 if(!teleOn)return;
 if(['w','a','s','d','q','e','r','f','arrowup','arrowdown','arrowleft','arrowright',' '].includes(k)){
  e.preventDefault();
 }
 if(k==='r'&&!teleKey['r'])teleLift('up');
 if(k==='f'&&!teleKey['f'])teleLift('down');
 if(k===' '){Object.keys(teleKey).forEach(x=>teleKey[x]=false);teleSend({vx:0,vy:0,wz:0});return}
 teleKey[k]=true;
});
addEventListener('keyup',e=>{teleKey[e.key.toLowerCase()]=false});
addEventListener('blur',()=>{Object.keys(teleKey).forEach(x=>teleKey[x]=false);
 if(teleOn)teleSend({vx:0,vy:0,wz:0})});
document.getElementById('telespd').onchange=e=>{teleSpeed=+e.target.value};
function restart(){act({action:'restart',pad:+padin.value,order:orderin.value,
                        speed:+speedin.value})}
async function tick(){
 const s=await (await fetch('/status.json')).json();
 const isReal=/^real/.test(s.phase||'');
 phase.textContent=s.phase; t.textContent=s.t.toFixed(1); state.textContent=s.state||'-';
 for(const id of ['s_score','s_racks','s_carry','s_col','s_gap','s_pad'])
  document.getElementById(id).style.display = isReal?'none':'';
 document.getElementById('controls').style.display = isReal?'none':'';
 camPaint(isReal);
 document.getElementById('cam').style.display = isReal?'none':'';
 const rh=document.getElementById('realhdr');
 if(isReal){const r=(s.real&&s.real.rates)||{}; const a=(s.real&&s.real.ages)||{};
  rh.textContent='cam '+(r.cam||0).toFixed(1)+' Hz · scan '+(r.scan||0).toFixed(1)+
   ' Hz · odom '+(r.odom||0).toFixed(1)+' Hz · jpeg '+Math.round((s.real&&s.real.jpeg_bytes||0)/1024)+
   ' KB · age '+(a.cam==null?'-':a.cam.toFixed(2))+' s';}else{rh.textContent='';}
 score.textContent=s.score; delivered.textContent=s.delivered;
 carry.textContent=s.carrying||'-';
 col.textContent=(s.collisions?s.collisions.wall+'/'+s.collisions.rack:'-');
 pad.textContent=(typeof s.pad==='number')?s.pad.toFixed(3):'-'; order.textContent=s.order;
 document.getElementById('nframes').textContent=s.frames;
 msf.textContent=(s.ms_frame||0).toFixed(0);
 gap.textContent = (s.gap===null||s.gap===undefined) ? '-' :
  (s.gap>=8 ? 'free' : (s.gap>=0?'+':'')+s.gap.toFixed(3)+' m -> '+(s.gap_rack||''));
 dot.className = s.phase==='running'?'on':(s.phase==='finished'?'done':'');
 if(s.hw){ hw=s.hw; tgt=hw.wheels;
  vec.textContent=`v ${hw.vx.toFixed(2)} / ${hw.vy.toFixed(2)} · ω ${hw.wz.toFixed(2)}`;
  ws.textContent=hw.wheels.map(v=>(v>=0?'+':'')+v.toFixed(2)).join('  ');
  angEl(hw.servo); }
 if(s.scan&&s.scan.length){ scan=s.scan; paintScan(); }
 cam=s.cam||null; if(cam) lastCam=cam; paintCam();
 if(s.reason) document.title='DASE7503 '+s.phase+' — '+s.reason;
 setTimeout(tick,120)}
function angEl(deg){
 angBox.textContent=deg.toFixed(0)+'°';
 liftlbl.textContent = deg<-40?'up (raised)':(deg>40?'down':'moving…');
 const r=deg*Math.PI/180;   // SVG y grows down: 0 deg = straight up, +deg = right
 arm.setAttribute('x2',55+Math.sin(r)*31);
 arm.setAttribute('y2',55-Math.cos(r)*31);
 servo2.textContent='servo S1 '+deg.toFixed(0)+'°';
 armText.textContent=deg<-40?'UP':(deg>40?'DOWN':'…');
}
tick();
</script>"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.0'

    def log_message(self, *a):                       # keep the console for the mission
        pass

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            body = PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith('/status.json'):
            with LOCK:
                body = json.dumps(STATUS).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith('/snapshot.jpg'):
            with LOCK:
                data = FRAME['jpeg']
            if not data:
                self.send_error(503, 'no frame yet')
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path.startswith('/stream.mjpg'):
            self.stream()
        elif self.path.startswith('/camstream.mjpg'):
            self.cam_stream()
        else:
            self.send_error(404)

    def stream(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        sent = -1
        try:
            while True:
                with LOCK:
                    if FRAME['n'] == sent:
                        LOCK.wait(1.0)
                    data, n = FRAME['jpeg'], FRAME['n']
                if data is None or n == sent:
                    continue
                sent = n
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                 b'Content-Length: ' + str(len(data)).encode() +
                                 b'\r\n\r\n' + data + b'\r\n')
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def cam_stream(self):
        """The robot's own camera, straight through. Nothing is drawn on it."""
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        sent = -1
        try:
            while True:
                with LOCK:
                    if CAM['n'] == sent:
                        LOCK.wait(1.0)
                    data, n = CAM['jpeg'], CAM['n']
                if data is None or n == sent:
                    continue
                sent = n
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                 b'Content-Length: ' + str(len(data)).encode() +
                                 b'\r\n\r\n' + data + b'\r\n')
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def do_POST(self):
        n = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            body = {}
        action = body.get('action')
        if action == 'cam':                         # page toggles the camera stream
            CAM_WANT['on'] = bool(body.get('on'))
            if not CAM_WANT['on']:
                with LOCK:
                    CAM['jpeg'] = None
            out = json.dumps({'ok': True, 'cam': CAM_WANT['on']}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(out)))
            self.end_headers()
            self.wfile.write(out)
            return
        if REAL['host'] and action in ('drive', 'lift', 'home', 'mission', 'axis'):
            # Teleop from the laptop: the page cannot talk to the Pi directly, so
            # forward the command and hand the Pi's answer back.
            out = real_post(action, body)
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(out)))
            self.end_headers()
            self.wfile.write(out)
            return
        if REAL['host']:                                # the robot runs it, not this page
            out = b'{"ok":false,"reason":"real mode: drive the robot, not the sim"}'
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(out)))
            self.end_headers()
            self.wfile.write(out)
            return
        if action == 'home':                          # sim mode: drive back to the start
            params = H.load_params(R.PARAMS)
            HOME['target'] = (float(params.get('start_x', 2.88)),
                              float(params.get('start_y', 1.00)),
                              float(params.get('start_yaw', math.pi)))
            TELE['t'] = -1e9
            out = json.dumps({'ok': True, 'sim': True,
                              'target': [round(v, 3) for v in HOME['target']]}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(out)))
            self.end_headers()
            self.wfile.write(out)
            return
        if action in ('drive', 'lift'):                # sim mode: drive the fake chassis
            if action == 'drive':
                cmd = (float(body.get('vx') or 0.0), float(body.get('vy') or 0.0),
                       float(body.get('wz') or 0.0))
                TELE['cmd'] = cmd
                if any(abs(v) > 1e-6 for v in cmd):   # a real keypress, not the idle zero
                    TELE['t'] = time.time()
                    HOME['target'] = None
            else:
                SERVO['want'] = str(body.get('cmd') or '').lower() == 'up'
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', '11')
            self.end_headers()
            self.wfile.write(b'{"ok":true}')
            return
        if action == 'pause':
            CTRL['pause'] = True
        elif action == 'resume':
            CTRL['pause'] = False
        elif action == 'abort':
            CTRL['abort'] = True
            CTRL['pause'] = False
        elif action == 'restart':
            pad = float(body.get('pad') or STATUS['pad'])
            order = (body.get('order') or STATUS['order']).strip().replace(' ', '')
            speed = float(body.get('speed') or STATUS['speed'])
            seed = int(body.get('seed') or STATUS['seed'])
            if RUNNER['thread'] and RUNNER['thread'].is_alive():
                CTRL['abort'] = True
                RUNNER['thread'].join(timeout=5)
            start_mission(seed, pad, order, STATUS['fps'], speed)
        out = b'{"ok":true}'
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(out)))
        self.end_headers()
        self.wfile.write(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8790)
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--pad', type=float, default=H.PATH_PAD)
    ap.add_argument('--order', default='A,B,C,D')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--no-mission', action='store_true')
    ap.add_argument('--sim-teleop', action='store_true',
                    help='drive the simulated chassis from the page keyboard')
    ap.add_argument('--real', metavar='HOST[:PORT]', default=None,
                    help='show the real robot instead of the sim: HOST[:PORT] of real_feed.py')
    ap.add_argument('--pi-host', default=None, help='Pi address when --real has no host')
    ap.add_argument('--origin', metavar='X,Y[,YAW]', default=None,
                    help='field pose of the odom origin; /odom restarts at zero on every bringup')
    args = ap.parse_args()

    if args.origin:
        _v = [float(s) for s in args.origin.split(',')]
        while len(_v) < 3:
            _v.append(0.0)
        globals()['ORIGIN'] = (_v[0], _v[1], _v[2])

    if args.real:
        host, _, port = args.real.partition(':')
        REAL['host'] = host or args.pi_host or '192.168.43.51'
        REAL['port'] = int(port) if port else 8097
        with LOCK:
            STATUS.update(fps=args.fps, speed=1.0, pad=None, order='REAL', seed=None)
        srv = ThreadingHTTPServer((args.host, args.port), Handler)
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        print('real stream: http://127.0.0.1:%d/  (pi %s:%d)' % (args.port, REAL['host'],
                                                                REAL['port']), flush=True)
        real_loop(REAL['host'], REAL['port'])
        return

    with LOCK:
        STATUS.update(fps=args.fps, speed=args.speed, pad=args.pad, order=args.order,
                      seed=args.seed)
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print('stream: http://127.0.0.1:%d/  (fps %.1f, speed %.2fx, pad %.3f, order %s)'
          % (args.port, args.fps, args.speed, args.pad, args.order), flush=True)
    if args.sim_teleop:
        sim_teleop(args.fps)
        return
    if args.no_mission:
        while True:
            time.sleep(3600)
    start_mission(args.seed, args.pad, args.order, args.fps, args.speed)
    RUNNER['thread'].join()
    with LOCK:
        print('mission %s at %.1f s: %s' % (STATUS['phase'], STATUS['t'], STATUS['reason']),
              flush=True)
    while True:                     # keep serving so the page can restart or re-watch
        time.sleep(3600)


if __name__ == '__main__':
    main()
