#!/usr/bin/env python3
"""Move the real chassis in a pattern you can watch, and sweep the lift servo.

Runs against `serial_base` (so /cmd_vel reaches the ESP32 over /dev/esp32 and
/lift_cmd reaches the MG996). Every step prints what it asked for and what the
encoders reported, so the numbers on screen and the wheels on the bench agree.

    python3 hw_demo.py --cycles 2
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class Demo(Node):
    def __init__(self, vmax, wmax):
        super().__init__('hw_demo')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lift = self.create_publisher(String, '/lift_cmd', 10)
        self.pose = (0.0, 0.0, 0.0)
        self.create_subscription(Odometry, '/odom_raw', self._on_odom, 10)
        self.vmax, self.wmax = vmax, wmax

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def drive(self, vx, vy, wz, secs, label):
        start = self.pose
        t0 = time.time()
        msg = Twist()
        while time.time() - t0 < secs:
            msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        msg.linear.x = msg.linear.y = msg.angular.z = 0.0
        for _ in range(15):
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
        dx = self.pose[0] - start[0]
        dy = self.pose[1] - start[1]
        dyaw = math.remainder(self.pose[2] - start[2], 2 * math.pi)
        print(f'  {label:<22} cmd ({vx:+.2f}, {vy:+.2f}, {wz:+.2f}) -> '
              f'dx {dx:+.3f} m  dy {dy:+.3f} m  dyaw {dyaw:+.3f} rad', flush=True)

    def lift_cmd(self, what, wait=2.2):
        msg = String()
        msg.data = what
        for _ in range(3):
            self.lift.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        print(f'  lift {what:<17} (servo S1 -> {"90" if what == "up" else "50"} deg)', flush=True)
        t0 = time.time()
        while time.time() - t0 < wait:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cycles', type=int, default=2)
    ap.add_argument('--vmax', type=float, default=0.10)
    ap.add_argument('--wmax', type=float, default=0.5)
    ap.add_argument('--secs', type=float, default=3.0)
    args = ap.parse_args()

    rclpy.init()
    demo = Demo(args.vmax, args.wmax)
    v, w, s = args.vmax, args.wmax, args.secs
    print(f'hardware demo: {args.cycles} cycle(s), v={v} m/s, w={w} rad/s, {s} s per step',
          flush=True)
    try:
        for cycle in range(args.cycles):
            print(f'cycle {cycle + 1}/{args.cycles}', flush=True)
            demo.drive(+v, 0.0, 0.0, s, 'forward')
            demo.drive(-v, 0.0, 0.0, s, 'backward')
            demo.drive(0.0, +v, 0.0, s, 'strafe left')
            demo.drive(0.0, -v, 0.0, s, 'strafe right')
            demo.drive(0.0, 0.0, +w, s, 'spin left')
            demo.drive(0.0, 0.0, -w, s, 'spin right')
            demo.lift_cmd('up')
            demo.lift_cmd('down')
    finally:
        demo.drive(0.0, 0.0, 0.0, 0.4, 'stop')
        demo.destroy_node()
        rclpy.shutdown()
    print('demo finished', flush=True)


if __name__ == '__main__':
    main()
