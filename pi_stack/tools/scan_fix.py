#!/usr/bin/env python3
"""Resample the MS200 scan onto a fixed angular grid.

The oradar driver publishes a variable number of beams per frame (85 to 270
beams in one minute on the bench) and recomputes angle_increment to match, so
every message covers a slightly different arc with a different resolution.
slam_toolbox allocates its scan buffer once from the first message and warns
"LaserRangeScan contains N range readings, expected 182" for every frame after
that; with the geometry shifting under it the scan matcher never converges and
/map is never published.

This node rewrites each frame onto a fixed 720-bin grid over [-pi, pi) at
0.5 deg, keeps the closest return per bin, and republishes with the same header
stamp and frame so the TF chain is untouched.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BINS = 720

# The lidar sits inside the mast: its own bracket and the cable loom come back
# at 0.05-0.22 m in a ring around it all the way round.  Left in, every pose on
# the trajectory paints that ring onto the map and the room ends up wrapped in
# a thick black halo.  Anything closer than this is the robot itself.
#
# This used to be a constant.  It is a parameter now because the lidar mount
# changes: mounted at the rear on 2026-11-25, the whole chassis body lands in
# one half of the scan and the cut-off has to be re-measured after every move
# (see tools/lidar_mount_cal.py).  Override at launch, no code edit:
#   ros2 run ... scan_fix.py --ros-args -p min_range:=0.34
MIN_RANGE = 0.30


class ScanFix(Node):
    def __init__(self):
        super().__init__('scan_fix')
        self.declare_parameter('min_range', MIN_RANGE)
        self.in_n = 0
        self.out_n = 0
        self._pub = self.create_publisher(LaserScan, '/scan_fixed', 5)
        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_timer(10.0, self._report)
        self.get_logger().info(
            'resampling /scan onto %d bins over [-pi, pi) -> /scan_fixed '
            '(dropping returns under %.2f m)' % (BINS, self._min_range()))

    def _min_range(self):
        return float(self.get_parameter('min_range').value)

    def _report(self):
        self.get_logger().info(
            'scan_fix: %d in, %d out (last in %d beams, %d under %.2f m dropped)'
            % (self.in_n, self.out_n, getattr(self, '_last_len', 0),
               getattr(self, '_dropped', 0), self._min_range()))

    def _on_scan(self, msg):
        self.in_n += 1
        self._last_len = len(msg.ranges)
        out = LaserScan()
        out.header = msg.header
        inc = 2.0 * math.pi / BINS
        out.angle_min = -math.pi
        out.angle_max = math.pi - inc
        out.angle_increment = inc
        out.time_increment = 0.0
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        rng = [float('inf')] * BINS
        amin, ainc = msg.angle_min, msg.angle_increment
        rmin, rmax = msg.range_min, msg.range_max
        lo = max(rmin, self._min_range())
        dropped = 0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= rmin or r >= rmax:
                continue
            if r < lo:
                dropped += 1
                continue
            a = amin + i * ainc
            b = int((a + math.pi) / inc) % BINS
            if r < rng[b]:
                rng[b] = r
        out.ranges = rng
        self._pub.publish(out)
        self.out_n += 1
        self._dropped = dropped


def main():
    rclpy.init()
    node = ScanFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
