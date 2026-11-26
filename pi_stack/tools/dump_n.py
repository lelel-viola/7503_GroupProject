#!/usr/bin/env python3
"""Dump K consecutive /scan sweeps so the range noise can be measured offline.

    python3 dump_n.py /tmp/sweeps.csv 12 6      # 12 sweeps over 6 s

Writes one row per beam: deg, r1, r2, ... rK.  Beam counts differ between
sweeps on this driver (452 vs 455), so the rows are binned onto the first
sweep's angle grid exactly like lidar_pose.py --frames does.
"""
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


class Dump(Node):
    def __init__(self, want, secs):
        super().__init__('sweep_dump')
        self.want = want
        self.secs = secs
        self.rows = []
        self.ang = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos)
        self.t0 = self.get_clock().now()

    def _on_scan(self, msg):
        if self.ang is None:
            self.ang = (msg.angle_min, msg.angle_increment, len(msg.ranges))
        a0, inc, n = self.ang
        if msg.angle_increment <= 0.0:
            return
        want = np.round((a0 + np.arange(n) * inc - msg.angle_min) / msg.angle_increment)
        want = want.astype(int)
        row = np.full(n, np.nan)
        ok = (want >= 0) & (want < len(msg.ranges))
        raw = np.asarray(msg.ranges, dtype=float)
        row[ok] = raw[want[ok]]
        self.rows.append(row)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/sweeps.csv'
    want = int(sys.argv[2]) if len(sys.argv) > 2 else 12
    secs = float(sys.argv[3]) if len(sys.argv) > 3 else 6.0
    rclpy.init()
    node = Dump(want, secs)
    t0 = node.get_clock().now()
    while (node.get_clock().now() - t0).nanoseconds < secs * 1e9 and len(node.rows) < want:
        rclpy.spin_once(node, timeout_sec=0.1)
    rows = node.rows[:want]
    a0, inc, n = node.ang
    with open(out, 'w', encoding='utf-8') as fh:
        fh.write('deg,' + ','.join('r%d' % (i + 1) for i in range(len(rows))) + '\n')
        for i in range(n):
            deg = math.degrees(a0 + i * inc)
            fh.write('%.3f' % deg)
            for row in rows:
                v = row[i]
                fh.write(',%.4f' % v if np.isfinite(v) else ',')
            fh.write('\n')
    print('wrote %s: %d sweeps x %d beams' % (out, len(rows), n))
    if len(rows) >= 2:
        grid = np.vstack(rows)
        finite = np.isfinite(grid)
        both = finite.all(axis=0)
        if both.any():
            sd = np.nanstd(grid[:, both], axis=0)
            print('per-beam sigma over the beams seen in all sweeps: '
                  'median %.4f m, 90th %.4f m, max %.4f m (n=%d)'
                  % (np.median(sd), np.percentile(sd, 90), sd.max(), both.sum()))
    try:
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
