#!/usr/bin/env python3
"""Score candidate field models against one scan taken with the robot on the pad.

The pose is NOT fitted: the robot is on the START pad, so its pose is the pad
nominal (2.72, 1.00, 180 deg) by definition.  For each candidate rectangle we
count how many scan points sit within TOL of one of its four walls and report
the median residual.  The best model is the one the data actually lies on.

    model_score.py
"""
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

POSE = (2.72, 1.00, math.radians(180.0))
MOUNT = (0.130, -0.040, math.radians(96.0))
R_MIN, R_MAX = 0.25, 3.60
TOL = 0.05

MODELS = [
    (0.00, 0.00, 3.02, 2.00, 'scoring rectangle'),
    (-0.03, -0.02, 3.08, 2.04, 'scoring + thickness'),
    (0.00, -0.05, 3.02, 2.10, 'south 5 cm out'),
    (-0.15, -0.30, 3.25, 2.55, 'old tuned model'),
    (-0.15, -0.42, 3.25, 2.55, 'old model + 12 cm'),
]


def frame():
    rclpy.init()
    node = Node('model_score')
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
    f = frame()
    if f is None:
        print('no scans on /scan')
        return
    a0, inc, ranges = f
    tx, ty, psi = MOUNT
    c, s = math.cos(psi), math.sin(psi)
    px, py, pyaw = POSE
    cf, sf = math.cos(pyaw), math.sin(pyaw)
    pts = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not (R_MIN <= r <= R_MAX):
            continue
        a = a0 + i * inc
        bx = c * r * math.cos(a) - s * r * math.sin(a) + tx
        by = s * r * math.cos(a) + c * r * math.sin(a) + ty
        by = -by
        pts.append((px + cf * bx - sf * by, py + sf * bx + cf * by))
    print('%d points, pose fixed at the pad (%.2f, %.2f, %.0f deg)'
          % (len(pts), px, py, math.degrees(pyaw)))
    print('%-24s %-34s %8s %8s' % ('model', 'x0 y0 w h', 'inliers', 'med res'))
    best = None
    for x0, y0, w, h, name in MODELS:
        walls = [(-1.0, 0.0, -x0), (1.0, 0.0, x0 + w),
                 (0.0, -1.0, -y0), (0.0, 1.0, y0 + h)]
        res = []
        for fx, fy in pts:
            d = min(abs(nx * fx + ny * fy + dd) for nx, ny, dd in walls)
            res.append(d)
        res = np.array(res)
        good = res[res <= TOL]
        med = float(np.median(good)) if len(good) else float('nan')
        print('%-24s %-34s %8d %8.3f' % (name, '%.2f %.2f %.2f %.2f' % (x0, y0, w, h),
                                         len(good), med))
        score = (len(good), -med)
        if best is None or score > best[0]:
            best = (score, name)
    print('best: %s' % best[1])


if __name__ == '__main__':
    main()
