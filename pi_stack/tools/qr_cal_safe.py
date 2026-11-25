#!/usr/bin/env python3
"""Only back up if the corridor behind really is empty."""
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

FRAME_ANGLE = math.radians(109.0)
BINS = 720


def main():
    want = float(sys.argv[1]) if len(sys.argv) > 1 else 0.15 + 0.30
    rclpy.init()

    class G(Node):
        def __init__(self):
            super().__init__('rear_check')
            self.prof = None
            self.create_subscription(LaserScan, '/scan_fixed', self.on_scan,
                                     qos_profile_sensor_data)

        def on_scan(self, msg):
            n = len(msg.ranges)
            if n == 0:
                return
            a = (msg.angle_min + np.arange(n) * msg.angle_increment
                 + math.pi) % (2 * math.pi) - math.pi
            r = np.asarray(msg.ranges, float)
            grid = np.full(BINS, np.inf)
            for ang, val in zip(a, r):
                if not math.isfinite(val) or val < msg.range_min:
                    continue
                b = int((ang + math.pi) / (2 * math.pi) * BINS) % BINS
                if val < grid[b]:
                    grid[b] = val
            self.prof = grid

    node = G()
    t0 = time.time()
    while node.prof is None and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.prof is None:
        print('no /scan_fixed')
        return 2

    bearing = FRAME_ANGLE + math.pi          # straight behind the robot
    half = math.radians(14.0)
    near = math.inf
    where = 0.0
    for k in range(BINS):
        ang = -math.pi + (k + 0.5) * 2 * math.pi / BINS
        if abs(((ang - bearing + math.pi) % (2 * math.pi)) - math.pi) <= half:
            if node.prof[k] < near:
                near = node.prof[k]
                where = ang
    print('rear corridor (+/-14 deg): %.2f m @ %+.0f deg'
          % (near, math.degrees((where - FRAME_ANGLE + math.pi) % (2 * math.pi) - math.pi)))
    node.destroy_node()
    rclpy.try_shutdown()

    if near < want:
        print('refusing to back up: need %.2f m' % want)
        return 1
    print('clear -- backing up')
    rc = os.system('cd "$HOME/7503_GroupProject/pi_stack" && python3 -u tools/qr_cal.py')
    return 0 if rc == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
