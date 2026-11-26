#!/usr/bin/env python3
"""Expose the real robot as HTTP so the laptop page can show it.

    python3 real_feed.py --port 8097

  GET /cam.mjpg        multipart JPEG straight from /camera/image_raw/compressed
  GET /cam.jpg         one frame
  GET /telemetry.json  odom, scan (90 points), lift word, QR, message rates

Nothing here publishes on the ROS side: it only listens.
"""
import argparse
import json
import os
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

MISSION_SH = os.path.join(os.path.expanduser('~'), '7503_GroupProject',
                          'pi_stack', 'remote_table3.sh')
HOME_POSE = (2.8955, 1.0500, math.pi)   # the jig pose a run starts from


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def home_step(x, y, yaw, tx, ty, tyaw):
    """One tick of the homing controller: (vx, vy, wz, arrived)."""
    dx, dy = tx - x, ty - y
    ex = math.cos(yaw) * dx + math.sin(yaw) * dy
    ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
    dist = math.hypot(dx, dy)
    dyaw = wrap(tyaw - yaw)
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


STATE = {
    'jpeg': None, 'jpeg_t': 0.0,
    'odom': None, 'odom_t': 0.0, 'raw': None, 'raw_pose': None,
    'scan': None, 'scan_t': 0.0,
    'lift': '', 'qr': '', 'qr_t': 0.0,
    'count': {'cam': 0, 'scan': 0, 'odom': 0},
    'started': time.time(),
}
LOCK = threading.Lock()
POINTS = 226
NODE = None


class Feed(Node):
    def __init__(self):
        super().__init__('real_feed')
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self._cam, 4)
        self.create_subscription(LaserScan, '/scan', self._scan, 4)
        self.create_subscription(Odometry, '/odom', self._odom, 6)
        self.create_subscription(Odometry, '/odom_raw', self._odom_raw, 6)
        self.create_subscription(String, '/lift_state', self._lift, 10)
        self.create_subscription(String, '/qr_detected', self._qr, 10)
        # Mission progress for the page: the game manager reports state changes on
        # /game_state and the score on /game_score.
        self.create_subscription(String, '/game_state', self._game_state, 10)
        self.create_subscription(Int32, '/game_score', self._game_score, 10)
        # lidar_pose.py publishes what it believes, so the page can show the wheels'
        # pose and the lidar's pose side by side.
        self.create_subscription(PoseStamped, '/lidar_pose', self._lidar_pose, 6)
        # and where the wheels alone would put the robot, anchored at start-up
        self.create_subscription(PoseStamped, '/wheel_pose', self._wheel_pose, 6)
        self.create_subscription(String, '/lidar_status', self._lidar_status, 6)
        STATE['mission'] = {'state': None, 'score': None, 'since': None}
        # Teleop: the laptop drives these through /drive and /lift.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lift_pub = self.create_publisher(String, '/lift_cmd', 10)
        # map->odom is published by the run (static anchor or lidar_pose); /odom
        # alone cannot be drawn on the field.
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.last_cmd = 0.0
        self.create_timer(0.15, self._deadman)
        # One-button homing: the page posts /home and this thread drives back to
        # HOME_POSE with the same mecanum primitives the mission uses.  Any manual
        # /drive cancels it.
        self.home_target = None
        self.home_state = {'active': False, 'dist': None, 'yaw': None}
        STATE['home'] = self.home_state

    def drive(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self.last_cmd = time.time()

    def lift(self, word):
        self.lift_pub.publish(String(data=word))

    def home_to(self, x, y, yaw):
        self.home_cancel()
        target = (float(x), float(y), float(yaw))
        self.home_target = target
        threading.Thread(target=self._home_loop, args=(target,), daemon=True).start()

    def home_cancel(self):
        self.home_target = None

    def _home_loop(self, target):
        started = time.time()
        while self.home_target is target and time.time() - started < 90.0:
            odom = STATE.get('odom')
            if odom is None:
                time.sleep(0.1)
                continue
            vx, vy, wz, done = home_step(odom['x'], odom['y'], odom['yaw'], *target)
            dist = math.hypot(target[0] - odom['x'], target[1] - odom['y'])
            self.home_state = {'active': not done, 'dist': round(dist, 3),
                               'yaw': round(math.degrees(wrap(target[2] - odom['yaw'])), 1)}
            STATE['home'] = self.home_state
            self.drive(vx, vy, wz)
            if done:
                break
            time.sleep(0.1)
        if self.home_target is target:
            self.home_target = None
            self.drive(0.0, 0.0, 0.0)
        self.home_state = {'active': False, 'dist': self.home_state.get('dist'),
                           'yaw': self.home_state.get('yaw')}
        STATE['home'] = self.home_state

    def _deadman(self):
        # The page sends a command every 120 ms while a key is held.  If the laptop
        # sleeps, the wifi drops, or the tab is closed, stop instead of running on
        # for ever with the last command.
        if self.last_cmd and time.time() - self.last_cmd > 0.6:
            self.last_cmd = 0.0
            self.drive(0.0, 0.0, 0.0)

    def _cam(self, msg):
        with LOCK:
            STATE['jpeg'] = bytes(msg.data)
            STATE['jpeg_t'] = time.time()
            STATE['count']['cam'] += 1

    def _scan(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return
        # Decimate evenly over the whole circle.  Truncating instead (pts[:POINTS])
        # kept only the first fifth of the sweep, so the field map showed one
        # lopsided fragment -- 72 deg of wall missing, and it looked like the cloud
        # was mis-rotated when in fact most of it had been thrown away.
        stride = max(1, int(math.ceil(n / float(POINTS))))
        pts = []
        for i in range(0, n, stride):
            r = msg.ranges[i]
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            pts.append([round(r, 3), round(msg.angle_min + i * msg.angle_increment, 4)])
        with LOCK:
            STATE['scan'] = pts
            STATE['scan_t'] = time.time()
            STATE['count']['scan'] += 1

    def _lidar_pose(self, msg):
        # lidar_pose.py solves the field walls on its own and republishes its own
        # answer here, before it is folded into map->odom.  Showing it next to the
        # mission's pose is the point: if the two arrows sit on top of each other
        # the wheels are being corrected, if they drift apart you can see how far.
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        with LOCK:
            STATE['lidar'] = {
                'x': round(msg.pose.position.x, 4),
                'y': round(msg.pose.position.y, 4),
                'yaw': round(yaw, 4),
                'n': STATE.get('lidar_n', 0) + 1,
            }
            STATE['lidar_n'] = STATE['lidar']['n']
            STATE['lidar_t'] = time.time()

    def _lidar_status(self, msg):
        # how much of the pose the walls actually pinned down ("2 walls, x and y
        # pinned" vs "1 wall, one axis pinned, the other is dead reckoning")
        with LOCK:
            STATE['lidar_status'] = str(msg.data)

    def _wheel_pose(self, msg):        # where the wheels alone would say the robot is, anchored where the run
        # started: lidar_pose freezes that offset and never updates it.  This is
        # the number worth watching -- map->odom is rewritten from the same fix,
        # so anything composed from it sits on the lidar arrow by construction.
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        with LOCK:
            STATE['wheel'] = {
                'x': round(msg.pose.position.x, 4),
                'y': round(msg.pose.position.y, 4),
                'yaw': round(yaw, 4),
            }
            STATE['wheel_t'] = time.time()

    def _odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        tw = msg.twist.twist
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        # /odom lives in the odom frame; the field map and HOME_POSE are in map.
        # Compose with map->odom when the run publishes it, and say so when it is
        # missing, otherwise the robot is drawn where the wheels started counting.
        frame = 'odom'
        x, y, wyaw = ox, oy, yaw
        try:
            tf = self.tf_buf.lookup_transform('map', 'odom', rclpy.time.Time())
            t = tf.transform.translation
            r = tf.transform.rotation
            oyaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y),
                              1.0 - 2.0 * (r.y * r.y + r.z * r.z))
            c, s = math.cos(oyaw), math.sin(oyaw)
            x = t.x + c * ox - s * oy
            y = t.y + s * ox + c * oy
            wyaw = wrap(oyaw + yaw)
            frame = 'map'
        except Exception:
            pass
        with LOCK:
            STATE['odom'] = {
                'x': round(x, 4),
                'y': round(y, 4),
                'yaw': round(wyaw, 4),
                'vx': round(tw.linear.x, 4),
                'vy': round(tw.linear.y, 4),
                'wz': round(tw.angular.z, 4),
            }
            STATE['odom_frame'] = frame
            STATE['odom_t'] = time.time()
            STATE['count']['odom'] += 1

    def _odom_raw(self, msg):
        # Keep the encoder pose out of STATE['odom']: on a table the wheels spin free
        # and that pose runs away, while the mission drives on the faked /odom.
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        prev = STATE['raw_pose']
        with LOCK:
            if prev is not None:
                dt = stamp - prev[2]
                if 0.0 < dt < 0.5:
                    dx, dy = p.x - prev[0], p.y - prev[1]
                    dyaw = (yaw - prev[3] + math.pi) % (2.0 * math.pi) - math.pi
                    c, s = math.cos(prev[3]), math.sin(prev[3])
                    k = 0.35                       # same first-order filter as the sim
                    cur = STATE['raw'] or {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
                    STATE['raw'] = {
                        'vx': round(cur['vx'] + k * ((dx * c + dy * s) / dt - cur['vx']), 4),
                        'vy': round(cur['vy'] + k * ((-dx * s + dy * c) / dt - cur['vy']), 4),
                        'wz': round(cur['wz'] + k * (dyaw / dt - cur['wz']), 4),
                    }
            STATE['raw_pose'] = (p.x, p.y, stamp, yaw)

    def _game_state(self, msg):
        STATE['mission'] = {'state': msg.data.strip(), 'since': time.time(),
                            'score': (STATE.get('mission') or {}).get('score')}

    def _game_score(self, msg):
        cur = STATE.get('mission') or {}
        STATE['mission'] = {'state': cur.get('state'), 'since': cur.get('since'),
                            'score': int(msg.data)}

    def _lift(self, msg):
        with LOCK:
            STATE['lift'] = msg.data.strip()

    def _qr(self, msg):
        with LOCK:
            STATE['qr'] = msg.data.strip()
            STATE['qr_t'] = time.time()


def snapshot():
    now = time.time()
    with LOCK:
        span = max(1.0, now - STATE['started'])
        tele = {
            't': round(now, 2),
            'odom': STATE['odom'],
            'raw': STATE['raw'],
            'scan': STATE['scan'] or [],
            'lift': STATE['lift'],
            'qr': STATE['qr'],
        'home': STATE.get('home'),
        'mission': STATE.get('mission'),
            'qr_age': round(now - STATE['qr_t'], 2) if STATE['qr_t'] else None,
            'rates': {k: round(v / span, 2) for k, v in STATE['count'].items()},
            'ages': {
                'cam': round(now - STATE['jpeg_t'], 2) if STATE['jpeg_t'] else None,
                'scan': round(now - STATE['scan_t'], 2) if STATE['scan_t'] else None,
                'odom': round(now - STATE['odom_t'], 2) if STATE['odom_t'] else None,
            },
            'jpeg_bytes': len(STATE['jpeg']) if STATE['jpeg'] else 0,
        }
        jpeg = STATE['jpeg']
    return tele, jpeg


# ---------------------------------------------------------------- the field map
# The laptop page draws the field onto the handout picture, which is rotated a
# quarter turn and mirrored, so the robot looks like it is somewhere else.  This
# is a plain top view in the field's own coordinates -- x towards START, y up,
# origin at the destination corner -- with the wheels' pose and the lidar's pose
# drawn together.  Green dots are /scan placed by the *lidar* pose: when the map
# is right they land on the barriers.
FIELD_W, FIELD_H = 3.02, 2.00
MAP_SCALE = 300.0
MAP_M = 44
RACKS = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
         'C': (1.314, 1.695), 'D': (1.922, 0.368)}
RACK_HX, RACK_HY = 0.10, 0.18
POSTS = ((2.48, 0.66), (0.74, 0.36))
POST = 0.06
START_BOX = (2.42, 0.60, 3.02, 1.40)
DEST_BOX = (0.00, 0.30, 0.80, 1.70)
CHASSIS_HX, CHASSIS_HY = 0.1144, 0.0945
# where the MS200 sits on the chassis, and how its zero ray is turned: the same
# numbers lidar_pose.py uses.  /scan is in the lidar frame, not the body frame --
# drawing it straight onto the pose rotates the whole cloud by -90 deg.
MOUNT = (0.130, -0.040, math.pi / 2.0)


def scan_to_field(scan, pose):
    """Place a /scan sweep in field coordinates through the mount and the pose."""
    cm, sm = math.cos(MOUNT[2]), math.sin(MOUNT[2])
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    out = []
    for rho, th in scan:
        if rho < 0.28 or rho > 3.40:
            continue
        px, py = rho * math.cos(th), rho * math.sin(th)
        bx = cm * px - sm * py + MOUNT[0]
        by = sm * px + cm * py + MOUNT[1]
        by = -by                     # the sensor hangs upside down
        out.append((pose['x'] + c * bx - s * by,
                    pose['y'] + s * bx + c * by))
    return out


def _mx(x):
    return MAP_M + x * MAP_SCALE


def _my(y):
    return MAP_M + (FIELD_H - y) * MAP_SCALE


def render_map():
    """Top view of the field: /scan by the lidar pose, both poses, their delta."""
    import io
    from PIL import Image, ImageDraw

    with LOCK:
        odom = dict(STATE['odom']) if STATE['odom'] else None
        lidar = dict(STATE['lidar']) if STATE.get('lidar') else None
        lidar_t = STATE.get('lidar_t') or 0.0
        wheel = dict(STATE['wheel']) if STATE.get('wheel') else None
        wheel_t = STATE.get('wheel_t') or 0.0
        scan = list(STATE['scan'] or [])
        mission = dict(STATE.get('mission') or {})
        odom_frame = STATE.get('odom_frame')
    now = time.time()
    fresh = lidar is not None and (now - lidar_t) < 2.0
    wheel_fresh = wheel is not None and (now - wheel_t) < 2.0
    if wheel_fresh:
        # the wheels' own idea, anchored where the run started -- not the pose
        # composed from the map->odom that the lidar rewrites every sweep
        odom = wheel
        odom_frame = 'map'

    w = int(FIELD_W * MAP_SCALE) + 2 * MAP_M
    h = int(FIELD_H * MAP_SCALE) + 2 * MAP_M + 54
    im = Image.new('RGB', (w, h), (250, 250, 248))
    d = ImageDraw.Draw(im, 'RGBA')

    d.rectangle([_mx(0), _my(FIELD_H), _mx(FIELD_W), _my(0)], outline=(20, 20, 20), width=2)
    for i in range(1, int(FIELD_W / 0.5)):
        d.line([_mx(i * 0.5), _my(0), _mx(i * 0.5), _my(FIELD_H)], fill=(228, 228, 224))
    for i in range(1, int(FIELD_H / 0.5)):
        d.line([_mx(0), _my(i * 0.5), _mx(FIELD_W), _my(i * 0.5)], fill=(228, 228, 224))
    d.rectangle([_mx(DEST_BOX[0]), _my(DEST_BOX[3]), _mx(DEST_BOX[2]), _my(DEST_BOX[1])],
                fill=(196, 226, 196, 150), outline=(120, 170, 120))
    d.rectangle([_mx(START_BOX[0]), _my(START_BOX[3]), _mx(START_BOX[2]), _my(START_BOX[1])],
                fill=(198, 216, 238, 150), outline=(120, 150, 190))
    for name, (rx, ry) in RACKS.items():
        d.rectangle([_mx(rx - RACK_HX), _my(ry + RACK_HY), _mx(rx + RACK_HX), _my(ry - RACK_HY)],
                    outline=(196, 150, 60), width=2)
        d.text((_mx(rx) - 3, _my(ry) - 5), name, fill=(150, 110, 40))
    for px, py in POSTS:
        d.rectangle([_mx(px - POST), _my(py + POST), _mx(px + POST), _my(py - POST)],
                    fill=(150, 150, 160), outline=(90, 90, 100))

    # the scan, placed by the lidar pose -- that is the honest picture: if the
    # dots do not sit on the barriers, the pose they were placed with is wrong
    ref = lidar if fresh else odom
    if ref and scan:
        for fx, fy in scan_to_field(scan, ref):
            # Keep a margin outside the barriers.  Clipping at exactly 0..3.02 x
            # 0..2.00 threw away every return *off a wall*: the barrier sits on the
            # edge, so its dots land 2-5 cm outside and only the mid-field clutter
            # survived -- the map looked empty except for a few stray points while
            # the frame actually held the north and west walls.
            if not (-0.30 <= fx <= FIELD_W + 0.30 and -0.30 <= fy <= FIELD_H + 0.30):
                continue
            d.ellipse([_mx(fx) - 1.6, _my(fy) - 1.6, _mx(fx) + 1.6, _my(fy) + 1.6],
                      fill=(30, 150, 90))

    def arrow(pose, colour, label):
        c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
        cs = [(pose['x'] + c * dx - s * dy, pose['y'] + s * dx + c * dy)
              for dx, dy in ((CHASSIS_HX, CHASSIS_HY), (-CHASSIS_HX, CHASSIS_HY),
                             (-CHASSIS_HX, -CHASSIS_HY), (CHASSIS_HX, -CHASSIS_HY))]
        d.polygon([(_mx(x), _my(y)) for x, y in cs], outline=colour, width=2)
        d.line([_mx(pose['x']), _my(pose['y']),
                _mx(pose['x'] + 0.20 * c), _my(pose['y'] + 0.20 * s)],
               fill=colour, width=3)
        d.text((_mx(pose['x']) + 8, _my(pose['y']) - 16), label, fill=colour)

    if odom:
        arrow(odom, (40, 70, 200), 'wheels')
    if fresh:
        arrow(lidar, (0, 150, 150), 'lidar')
    status = STATE.get('lidar_status') or ''
    if fresh and status.startswith('1 wall'):
        # one wall fixes one coordinate only; saying so beats a confident arrow
        d.rectangle([_mx(0), _my(FIELD_H), _mx(0) + 420, _my(FIELD_H) + 26],
                    fill=(255, 244, 214), outline=(210, 160, 40))
        d.text((_mx(0) + 8, _my(FIELD_H) + 8), 'weak: ' + status, fill=(150, 90, 20))
    elif not fresh and not STATE.get('lidar'):
        # The solver runs but refuses to publish, or it is not running at all -- the
        # two look identical on this map unless the node says why.
        if status:
            d.rectangle([MAP_M + 4, MAP_M + 4, MAP_M + 640, MAP_M + 30],
                        fill=(255, 244, 214), outline=(210, 160, 40))
            d.text((MAP_M + 8, MAP_M + 8), 'solver running: ' + status, fill=(150, 90, 20))
        else:
            d.text((MAP_M + 8, MAP_M + 8),
                   'no /lidar_pose yet -- start the solver:  bash ~/7503_GroupProject/'
                   'pi_stack/pose_daemon.sh',
                   fill=(170, 40, 40))
    elif not fresh:
        # it published before and stopped: stale, not broken
        d.text((MAP_M + 8, MAP_M + 8),
               'solver stopped publishing %.0f s ago -- %s'
               % (now - lidar_t, status or 'no status'),
               fill=(170, 40, 40))

    lines = []
    frame = 'map' if odom_frame == 'map' else 'odom'
    if odom:
        # in the map frame this is not the wheels any more: map->odom is written by
        # the solver, so the composed pose is the one the mission actually drives to
        name = 'pose  ' if frame == 'map' else 'wheels'
        lines.append('%s  x %+0.3f  y %+0.3f  yaw %+7.1f  (%s frame%s)'
                     % (name, odom['x'], odom['y'], math.degrees(odom['yaw']), frame,
                        ', anchored on the wheels' if wheel_fresh else ''))
    if fresh:
        lines.append('lidar   x %+0.3f  y %+0.3f  yaw %+7.1f  (%.1f s ago)'
                     % (lidar['x'], lidar['y'], math.degrees(lidar['yaw']), now - lidar_t))
    if odom and fresh:
        dx, dy = lidar['x'] - odom['x'], lidar['y'] - odom['y']
        dyaw = math.degrees(wrap(lidar['yaw'] - odom['yaw']))
        lines.append('difference  %.3f m   %+.1f deg' % (math.hypot(dx, dy), dyaw))
        d.line([_mx(odom['x']), _my(odom['y']), _mx(lidar['x']), _my(lidar['y'])],
               fill=(220, 60, 60), width=2)
    elif odom and frame == 'map':
        # the arrow above is already the solver's answer -- it arrives as map->odom,
        # and the copy on /lidar_pose is only the picture of it
        lines.append('map->odom comes from the lidar (/lidar_pose copy silent)')
    elif odom:
        lines.append('no map->odom yet and no /lidar_pose: dead reckoning only')
    if mission.get('state'):
        lines.append('mission %s   score %s' % (mission.get('state'), mission.get('score')))
    for i, text in enumerate(lines):
        d.text((MAP_M, MAP_M + int(FIELD_H * MAP_SCALE) + 6 + 11 * i), text, fill=(30, 30, 30))

    buf = io.BytesIO()
    im.save(buf, 'PNG')
    return buf.getvalue()


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *args):
        pass

    def _jpeg_headers(self, n):
        self.send_response(200)
        self.send_header('Content-Type', 'image/jpeg')
        self.send_header('Content-Length', str(n))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()

    def do_GET(self):
        path = self.path.split('?')[0]
        if path == '/cam.jpg':
            _, jpeg = snapshot()
            if jpeg is None:
                self.send_error(503, 'no frame yet')
                return
            self._jpeg_headers(len(jpeg))
            self.wfile.write(jpeg)
            return
        if path == '/telemetry.json':
            tele, _ = snapshot()
            body = json.dumps(tele).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
            return
        if path in ('/map.png', '/map.jpg'):
            png = render_map()
            self.send_response(200)
            self.send_header('Content-Type', 'image/png')
            self.send_header('Content-Length', str(len(png)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(png)
            return
        if path == '/map.html':
            # one-second self refresh: leave this open on a second screen while
            # the run is going and the map keeps up without touching anything
            page = (b'<!doctype html><meta http-equiv="refresh" content="1">'
                    b'<title>field</title>'
                    b'<body style="margin:0;background:#111">'
                    b'<img src="/map.png" style="width:100%;height:auto">')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(page)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(page)
            return
        if path == '/cam.mjpg':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last = None
            try:
                while True:
                    _, jpeg = snapshot()
                    if jpeg is not None and jpeg is not last:
                        last = jpeg
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n')
                        self.wfile.write(('Content-Length: %d\r\n\r\n' % len(jpeg)).encode())
                        self.wfile.write(jpeg + b'\r\n')
                        self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                return
            return
        if path in ('/', '/index.html'):
            tele, _ = snapshot()
            body = ('<html><body style="background:#111;color:#ddd;font-family:monospace">'
                    '<img src="/cam.mjpg" style="width:100%%;max-width:900px">'
                    '<pre>%s</pre></body></html>' % json.dumps(tele, indent=1)[:1200]).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)

    def do_POST(self):
        path = self.path.split('?')[0]
        n = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            self.send_error(400, 'bad json')
            return
        reply = {'ok': False}
        if path == '/drive':
            # only a real keypress cancels homing: the page also posts an idle zero
            # every ~110 ms while TELEOP is armed
            if any(abs(float(body.get(k, 0.0) or 0.0)) > 1e-6 for k in ('vx', 'vy', 'wz')):
                NODE.home_cancel()
            NODE.drive(body.get('vx', 0.0), body.get('vy', 0.0), body.get('wz', 0.0))
            reply = {'ok': True, 'vx': body.get('vx', 0.0), 'vy': body.get('vy', 0.0),
                     'wz': body.get('wz', 0.0)}
        elif path == '/mission':
            # The stack script restarts this very node, so acknowledge first and
            # hand the work to a detached session.
            def _kick():
                time.sleep(0.6)
                import subprocess
                subprocess.Popen(['setsid', 'bash', MISSION_SH],
                                 cwd=os.path.dirname(MISSION_SH),
                                 stdout=open('/tmp/mission_once.log', 'ab'),
                                 stderr=subprocess.STDOUT, start_new_session=True)
            threading.Thread(target=_kick, daemon=True).start()
            reply = {'ok': True, 'script': MISSION_SH}
        elif path == '/mission/stop':
            import subprocess
            subprocess.run(['pkill', '-9', '-f', 'game_manager'], check=False)
            subprocess.run(['pkill', '-9', '-f', 'mission_supervisor'], check=False)
            reply = {'ok': True, 'stopped': True}
        elif path == '/home':
            tx = float(body.get('x', HOME_POSE[0]))
            ty = float(body.get('y', HOME_POSE[1]))
            tyaw = float(body.get('yaw', HOME_POSE[2]))
            NODE.home_to(tx, ty, tyaw)
            reply = {'ok': True, 'x': tx, 'y': ty, 'yaw': tyaw}
        elif path == '/axis':
            # The motor polarity is a parameter of serial_base, not of the page,
            # so flipping it here also fixes the mission's own commands.
            name = str(body.get('name', '')).strip()
            on = bool(body.get('on'))
            # float parameters take the number itself; the switches take a bool
            FLOATS = ('straight_trim', 'odom_scale_v', 'odom_scale_w')
            if name not in ('invert_vx', 'invert_vy', 'invert_wz', 'invert_odom') + FLOATS:
                reply = {'ok': False, 'reason': 'unknown axis %r' % name}
            else:
                import subprocess
                if name in FLOATS:
                    value = '%.4f' % float(body.get('on'))
                else:
                    value = 'true' if on else 'false'
                # the ros2 CLI talks to a daemon that may still hold a stale node
                # list, so give it a couple of tries before believing it
                said = ''
                ok = False
                for attempt in range(4):
                    out = subprocess.run(
                        ['ros2', 'param', 'set', '/serial_base', name, value],
                        capture_output=True, text=True, timeout=15)
                    said = (out.stdout + out.stderr).strip()[:200]
                    ok = out.returncode == 0
                    if ok:
                        break
                    time.sleep(0.8)
                reply = {'ok': ok, 'name': name, 'on': on, 'value': value,
                         'tries': attempt + 1, 'said': said}
        elif path == '/lift':
            word = str(body.get('cmd', '')).strip().lower()
            if word in ('up', 'down'):
                NODE.lift(word)
                reply = {'ok': True, 'cmd': word}
            else:
                reply = {'ok': False, 'reason': "cmd must be 'up' or 'down'"}
        else:
            self.send_error(404)
            return
        data = json.dumps(reply).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8097)
    ap.add_argument('--host', default='0.0.0.0')
    args = ap.parse_args()

    global NODE
    rclpy.init()
    node = Feed()
    NODE = node
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print('real_feed on http://%s:%d  (/cam.mjpg /telemetry.json)' % (args.host, args.port),
          flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
