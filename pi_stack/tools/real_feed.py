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
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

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
POINTS = 90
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
        STATE['mission'] = {'state': None, 'score': None, 'since': None}
        # Teleop: the laptop drives these through /drive and /lift.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lift_pub = self.create_publisher(String, '/lift_cmd', 10)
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
        stride = max(1, n // POINTS)
        pts = []
        for i in range(0, n, stride):
            r = msg.ranges[i]
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            pts.append([round(r, 3), round(msg.angle_min + i * msg.angle_increment, 4)])
        with LOCK:
            STATE['scan'] = pts[:POINTS]
            STATE['scan_t'] = time.time()
            STATE['count']['scan'] += 1

    def _odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        tw = msg.twist.twist
        with LOCK:
            STATE['odom'] = {
                'x': round(msg.pose.pose.position.x, 4),
                'y': round(msg.pose.pose.position.y, 4),
                'yaw': round(yaw, 4),
                'vx': round(tw.linear.x, 4),
                'vy': round(tw.linear.y, 4),
                'wz': round(tw.angular.z, 4),
            }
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
