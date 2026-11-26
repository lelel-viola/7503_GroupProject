#!/usr/bin/env python3
"""Turn one full circle, merge every scan into the frame the robot started in,
and dump the result so it can be plotted and matched against the field.

  python3 tools/spin_map.py --out /tmp/spin.csv --wz 0.35
"""
import argparse
import io
import json
import math
import urllib.request

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

FEED = 'http://127.0.0.1:8097'
MIN_R, MAX_R = 0.35, 4.00


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def drive(vx, vy, wz):
    body = json.dumps({'vx': vx, 'vy': vy, 'wz': wz}).encode()
    req = urllib.request.Request(FEED + '/drive', data=body,
                                 headers={'Content-Type': 'application/json'})
    try:
        urllib.request.urlopen(req, timeout=1.5).read()
    except Exception:
        pass


class Spin(Node):
    def __init__(self):
        super().__init__('spin_map')
        qos = QoSProfile(depth=20)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.pos = None
        self.frames = 0
        self.pts = []
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)

    def on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pos = (p.position.x, p.position.y, yaw)

    def on_scan(self, msg):
        if self.pos is None:
            return
        r = np.asarray(msg.ranges, dtype=float)
        inc = float(msg.angle_increment)
        a = float(msg.angle_min) + inc * np.arange(len(r), dtype=float)
        ok = np.isfinite(r) & (r > MIN_R) & (r < MAX_R)
        if ok.sum() < 20:
            return
        r, a = r[ok], a[ok]
        self.frames += 1
        self.pts.append((self.pos[0], self.pos[1], self.pos[2], a, r))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--wz', type=float, default=0.35)
    ap.add_argument('--out', default='/tmp/spin.csv')
    ap.add_argument('--turns', type=float, default=1.0)
    ap.add_argument('--offset-x', type=float, default=0.130,
                    help='sensor x in the body frame (metres)')
    ap.add_argument('--offset-y', type=float, default=-0.040,
                    help='sensor y in the body frame (metres)')
    ap.add_argument('--offset-yaw', type=float, default=96.0,
                    help='sensor yaw in the body frame (degrees)')
    ap.add_argument('--yaw-scale', type=float, default=1.0,
                    help='correct the odometry yaw before merging')
    args = ap.parse_args()

    rclpy.init()
    node = Spin()
    for _ in range(200):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.frames:
            break
    if node.pos is None or not node.pts:
        print('spin_map: no scans on /scan, nothing to do')
        return

    x0, y0, t0 = node.pos
    print('spin_map: start odom (%.3f, %.3f, %.1f deg)' % (x0, y0, math.degrees(t0)),
          flush=True)
    last = t0
    turned, shown = 0.0, 0.0
    target = 2.0 * math.pi * args.turns + 0.30
    while turned < target:
        drive(0.0, 0.0, args.wz)
        rclpy.spin_once(node, timeout_sec=0.06)
        if node.pos is None:
            continue
        turned += abs(wrap(node.pos[2] - last))
        last = node.pos[2]
        if turned - shown > 1.0:
            shown = turned
            print('spin_map: turned %5.0f deg, %d frames' % (math.degrees(turned), node.frames),
                  flush=True)
    drive(0.0, 0.0, 0.0)
    for _ in range(30):
        drive(0.0, 0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=0.02)
    print('spin_map: done, %.0f deg, %d frames' % (math.degrees(turned), node.frames), flush=True)

    rows = []
    psi = math.radians(args.offset_yaw)
    ox, oy = args.offset_x, args.offset_y
    for (px, py, pyaw, a, r) in node.pts:
        # plant frame = the chassis frame at the start of the turn
        wx = px * math.cos(t0) + py * math.sin(t0)
        wy = -px * math.sin(t0) + py * math.cos(t0)
        d = wrap(pyaw - t0) * args.yaw_scale
        # the sensor sits off the rotation axis, so its own position has to be
        # carried round with the body or every object is smeared by 2*|offset|
        sx = ox * math.cos(d) - oy * math.sin(d)
        sy = ox * math.sin(d) + oy * math.cos(d)
        ang = a + psi + d
        X = wx + sx + r * np.cos(ang)
        Y = wy + sy + r * np.sin(ang)
        rows.append(np.stack([X, Y], axis=1))
    pts = np.concatenate(rows)
    with io.open(args.out, 'w', encoding='utf-8', newline='\n') as fh:
        for x, y in pts:
            fh.write('%.3f,%.3f\n' % (x, y))
    print('spin_map: %d points written to %s' % (len(pts), args.out), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
