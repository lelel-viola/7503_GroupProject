#!/usr/bin/env python3
"""Why does the wall match find nothing?  Print the residual histogram per stored wall."""
import json
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Debug(Node):
    def __init__(self):
        super().__init__('wall_debug')
        self.msg = None
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)

    def cb(self, msg):
        self.msg = msg


def main():
    data = json.load(open(os.path.expanduser('~/maps/walls.json')))
    mx, my, mth = data['robot']
    ox0, oy0, oth0 = data['odom']
    rclpy.init()
    node = Debug()
    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.msg is not None:
            break
    tf = None
    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = node.buf.lookup_transform('odom', 'base_link', Time(), Duration(seconds=0.3))
            break
        except Exception:
            continue
    try:
        t = tf
        ox, oy = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        oth = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    except Exception as exc:
        print('tf failed', exc)
        return 2
    x = ox + (mx - ox0)
    y = oy + (my - oy0)
    th = wrap(oth + wrap(mth - oth0))
    print('odom now (%.3f %.3f %.1f deg) -> assumed map pose (%.3f %.3f %.1f deg)'
          % (ox, oy, math.degrees(oth), x, y, math.degrees(th)))

    msg = node.msg
    pts = []
    for i, r in enumerate(msg.ranges):
        if not math.isfinite(r) or r < 0.30 or r > 3.5:
            continue
        a = msg.angle_min + i * msg.angle_increment
        pts.append((math.degrees(a), x + r * math.cos(a + th), y + r * math.sin(a + th), r))
    print('usable beams %d' % len(pts))

    for W in data['walls']:
        nx, ny = W['n']
        d = W['d']
        pred = d - (nx * x + ny * y)
        e = np.array([nx * px + ny * py - d for _, px, py, _ in pts])
        near = e[np.abs(e) < 0.5]
        print(' wall normal %+6.1f d %6.3f pred %6.3f | within 0.5 m: %3d | median e %+0.3f'
              % (math.degrees(math.atan2(ny, nx)), d, pred, len(near),
                 float(np.median(near)) if len(near) else float('nan')))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
