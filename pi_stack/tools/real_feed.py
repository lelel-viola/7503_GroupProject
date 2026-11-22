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
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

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
        # Teleop: the laptop drives these through /drive and /lift.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lift_pub = self.create_publisher(String, '/lift_cmd', 10)
        self.last_cmd = 0.0
        self.create_timer(0.15, self._deadman)

    def drive(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self.last_cmd = time.time()

    def lift(self, word):
        self.lift_pub.publish(String(data=word))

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
            NODE.drive(body.get('vx', 0.0), body.get('vy', 0.0), body.get('wz', 0.0))
            reply = {'ok': True, 'vx': body.get('vx', 0.0), 'vy': body.get('vy', 0.0),
                     'wz': body.get('wz', 0.0)}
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
