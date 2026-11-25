#!/usr/bin/env python3
"""What the map is actually built from: how much real geometry the lidar gives."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Stats(Node):
    def __init__(self):
        super().__init__('scan_stats')
        self.frames = []
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        if len(self.frames) < 20:
            self.frames.append(msg)

    def report(self):
        if not self.frames:
            print('no frames')
            return
        m = self.frames[-1]
        print('driver frame: %d beams, angle_min %.3f angle_max %.3f inc %.4f'
              % (len(m.ranges), m.angle_min, m.angle_max, m.angle_increment))
        print('stated range: %.2f .. %.2f m' % (m.range_min, m.range_max))
        tot = valid = self_ret = 0
        rs = []
        for f in self.frames:
            for r in f.ranges:
                tot += 1
                if math.isfinite(r) and r > 0.0:
                    valid += 1
                    rs.append(r)
                    if r < 0.28:
                        self_ret += 1
        rs.sort()
        n = len(rs)
        print('frames sampled: %d' % len(self.frames))
        print('finite returns: %d of %d (%.1f %%)' % (valid, tot, 100.0 * valid / tot))
        print('self returns < 0.28 m: %d (%.1f %% of finite)' % (self_ret, 100.0 * self_ret / n))
        usable = [r for r in rs if r >= 0.28]
        if usable:
            print('usable points/frame: %.0f' % (len(usable) / len(self.frames)))
            print('range p10 %.2f  median %.2f  p90 %.2f  max %.2f'
                  % (usable[int(0.1 * len(usable))], usable[len(usable) // 2],
                     usable[int(0.9 * len(usable))], usable[-1]))


def main():
    rclpy.init()
    node = Stats()
    while len(node.frames) < 20:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.report()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
