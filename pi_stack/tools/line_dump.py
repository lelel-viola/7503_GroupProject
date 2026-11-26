#!/usr/bin/env python3
"""Where does each fitted line sit in the field?

A fitted line is stored in the body frame as n.dot(p) + d = 0.  The chassis
centre is the body origin, so |d| is the perpendicular distance from the
centre to the line, and in field coordinates the line is
    n_f.dot(p - c) + d = 0   ->   n_f.dot(p) + (d - n_f.dot(c)) = 0
which fixes the wall coordinate it stands for.
"""
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

sys.path.insert(0, '/home/rsi-bd-11/7503_GroupProject/pi_stack/tools')
from lidar_pose import segments  # noqa: E402

POSE = (2.72, 1.00, math.radians(180.0))
MOUNT = (0.130, -0.040, math.radians(96.0))
FIELD = (0.0, 0.0, 3.02, 2.00)          # x0, y0, w, h
R_MIN, R_MAX = 0.25, 3.60


def frame():
    rclpy.init()
    node = Node('line_dump')
    got = []
    node.create_subscription(LaserScan, '/scan',
                             lambda m: got.append((m.angle_min, m.angle_increment,
                                                   list(m.ranges))), 10)
    t_end = node.get_clock().now().nanoseconds / 1e9 + 2.0
    while node.get_clock().now().nanoseconds / 1e9 < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return got[len(got) // 2] if got else None


def main():
    pose = POSE
    if len(sys.argv) >= 4:
        pose = (float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3])))
    f = frame()
    if f is None:
        print('no scans on /scan')
        return
    a0, inc, ranges = f
    tx, ty, psi = MOUNT
    c, s = math.cos(psi), math.sin(psi)
    pts = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not (R_MIN <= r <= R_MAX):
            continue
        a = a0 + i * inc
        # upside-down sensor: flip the ray in y inside the mount rotation
        qx, qy = r * math.cos(a), -r * math.sin(a)
        bx = c * qx - s * qy + tx
        by = s * qx + c * qy + ty
        pts.append((bx, by, 0.0))
    pts.reverse()
    lines = segments(pts)
    px, py, pyaw = pose
    cf, sf = math.cos(pyaw), math.sin(pyaw)
    print('pose (%.2f, %.2f, %+.1f deg), %d points, %d lines'
          % (px, py, math.degrees(pyaw), len(pts), len(lines)))
    x0, y0, w, h = FIELD
    print('%-7s %-9s %-8s %-30s' % ('len', 'fielddeg', 'from_c', 'stands for'))
    for ln in lines:
        nx, ny = ln['n']
        d = ln['d']
        fnx = cf * nx - sf * ny
        fny = sf * nx + cf * ny
        b = d - (fnx * px + fny * py)
        out = []
        if abs(fnx) > 0.92:                     # wall runs along y
            x = -b / fnx
            out.append('x=%.2f (model %.2f/%.2f, err %+.2f)'
                       % (x, x0, x0 + w, min(abs(x - x0), abs(x - (x0 + w)))))
        if abs(fny) > 0.92:                     # wall runs along x
            y = -b / fny
            out.append('y=%.2f (model %.2f/%.2f, err %+.2f)'
                       % (y, y0, y0 + h, min(abs(y - y0), abs(y - (y0 + h)))))
        print('%-7.2f %-9.1f %-8.3f %s'
              % (ln['len'], math.degrees(math.atan2(fny, fnx)), abs(d),
                 '; '.join(out) or 'diagonal (not a wall)'))


if __name__ == '__main__':
    main()
