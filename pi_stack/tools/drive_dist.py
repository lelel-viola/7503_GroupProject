#!/usr/bin/env python3
"""Drive a straight line of a known *odometry* length, then stop.

Ground truth for the odometry scale cannot come from the lidar in this room:
the scans are sparse, half the returns are the robot itself and the walls are
so close that the translation fit picks up noise instead of motion (the fitted
direction jumps around by 90 degrees between two bursts of one straight line).
So we drive exactly one metre by odometry and let a tape measure say what the
robot really did.

    python3 tools/drive_dist.py --dist 1.000 --speed 0.15
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Driver(Node):
    def __init__(self):
        super().__init__('drive_dist')
        self.pose = None
        self.create_subscription(Odometry, '/odom_raw', self._on_odom, 20)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 20)

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw)

    def send(self, vx, wz=0.0):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub.publish(msg)

    def wait_pose(self, timeout=5.0):
        t0 = time.time()
        while self.pose is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.pose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dist', type=float, default=1.000)
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--sign', type=float, default=1.0)
    args = ap.parse_args()

    rclpy.init()
    node = Driver()
    start = node.wait_pose()
    if start is None:
        print('no /odom_raw -- is serial_base running?')
        return 1
    print('start  x %+.3f  y %+.3f  yaw %+.1f deg'
          % (start[0], start[1], math.degrees(start[2])))
    print('driving %.3f m at %.2f m/s (odometry)' % (args.dist, args.speed))

    t0 = time.time()
    last_print = 0.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.01)
            p = node.pose
            travelled = math.hypot(p[0] - start[0], p[1] - start[1])
            if travelled >= args.dist:
                break
            if time.time() - t0 > args.dist / args.speed * 3.0 + 5.0:
                print('timeout at %.3f m' % travelled)
                break
            slow = 0.5 if args.dist - travelled < 0.08 else 1.0
            node.send(args.speed * args.sign * slow)
            time.sleep(0.02)
            if time.time() - last_print > 0.5:
                last_print = time.time()
                print('  %.3f m  (%.1f s)' % (travelled, time.time() - t0))
    finally:
        for _ in range(40):
            node.send(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.005)

    end = node.pose
    travelled = math.hypot(end[0] - start[0], end[1] - start[1])
    print('stop   x %+.3f  y %+.3f  yaw %+.1f deg' % (end[0], end[1], math.degrees(end[2])))
    print('odometry says the car moved %.3f m in %.1f s' % (travelled, time.time() - t0))
    print('measure it with a tape: real/odom is the scale we have been looking for')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
