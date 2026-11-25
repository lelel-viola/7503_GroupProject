#!/usr/bin/env python3
"""Look for holes in what the MS200 driver reports.

The driver publishes between 85 and 450 beams per message.  If the angular
grid it advertises stays a full circle while the beam count changes, every
resample in scan_fix lands the points at the wrong angles and the map smears.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__('scan_grid')
        self.frames = []
        self.create_subscription(LaserScan, '/scan', self._on, qos_profile_sensor_data)

    def _on(self, msg):
        n = len(msg.ranges)
        span = msg.angle_max - msg.angle_min
        implied = span / msg.angle_increment if msg.angle_increment else float('nan')
        good = sum(1 for r in msg.ranges if math.isfinite(r) and r > 0.02)
        self.frames.append((n, msg.angle_min, msg.angle_max, msg.angle_increment,
                            span, implied, good, msg.scan_time, msg.time_increment))


def main():
    rclpy.init()
    node = Probe()
    while len(node.frames) < 10:
        rclpy.spin_once(node, timeout_sec=0.5)
    print('   n   angle_min  angle_max  increment     span   span/inc   good  scan_time  time_inc')
    for f in node.frames:
        print('%4d  %+9.4f  %+9.4f  %9.5f  %7.4f  %8.1f  %5d  %9.5f  %8.5f'
              % (f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8]))
    ns = [f[0] for f in node.frames]
    inc = [f[3] for f in node.frames]
    print()
    print('beams %d..%d (spread %d)   increment %.5f..%.5f'
          % (min(ns), max(ns), max(ns) - min(ns), min(inc), max(inc)))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
