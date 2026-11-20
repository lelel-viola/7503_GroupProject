#!/usr/bin/env python3
"""Bench check of the real base: signs, deadband, and odometry scale.

Publishes /cmd_vel for a few seconds at a time and watches what the firmware
reports back through serial_base, so a reversed wheel, a stuck encoder or a
wrong counts-per-revolution shows up as a number instead of "it looks fine".

    ros2 run robot_bringup serial_base.py --ros-args -p port:=/dev/esp32   # one shell
    python3 base_check.py                                                  # another

Every test prints commanded vs measured so it can be pasted into the
bring-up record.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class BaseCheck(Node):
    def __init__(self):
        super().__init__('base_check')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pose = None
        self.create_subscription(Odometry, '/odom_raw', self._on_odom, 20)

    def _on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.position.x, p.position.y, yaw,
                     msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                     msg.twist.twist.angular.z)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_odom(self, timeout=8.0):
        end = time.monotonic() + timeout
        while self.pose is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.pose

    def drive(self, vx, vy, wz, seconds):
        start = self.wait_odom()
        if start is None:
            print('  no /odom_raw -- is serial_base running?')
            return None
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.pub.publish(Twist())
        self.spin_for(1.2)
        stop = self.pose
        dx = stop[0] - start[0]
        dy = stop[1] - start[1]
        dyaw = math.atan2(math.sin(stop[2] - start[2]),
                          math.cos(stop[2] - start[2]))
        return dx, dy, dyaw, stop[3], stop[4], stop[5]


def report(name, cmd, res, expect):
    if res is None:
        return
    dx, dy, dz, tvx, tvy, twz = res
    print(f'{name:<18} cmd {cmd:<22} -> dx {dx:+.3f} dy {dy:+.3f} '
          f'dyaw {dz:+.3f} | twist vx {tvx:+.3f} vy {tvy:+.3f} wz {twz:+.3f}')
    got = {'dx': dx, 'dy': dy, 'dyaw': dz}[expect[0]]
    ok = (got > 0) if expect[1] > 0 else (got < 0)
    print(f'{"":<18} {"PASS" if ok else "FAIL"}  expected {expect[0]} '
          f'{"positive" if expect[1] > 0 else "negative"}')


def main():
    rclpy.init()
    node = BaseCheck()
    print('waiting for /odom_raw ...')
    if node.wait_odom() is None:
        print('FAIL: no /odom_raw at all')
        return
    print('baseline', tuple(round(v, 3) for v in node.pose))

    report('forward', 'vx=+0.06', node.drive(0.06, 0.0, 0.0, 3.0), ('dx', 1))
    report('backward', 'vx=-0.06', node.drive(-0.06, 0.0, 0.0, 3.0), ('dx', -1))
    report('strafe left', 'vy=+0.06', node.drive(0.0, 0.06, 0.0, 3.0), ('dy', 1))
    report('strafe right', 'vy=-0.06', node.drive(0.0, -0.06, 0.0, 3.0), ('dy', -1))
    report('spin left', 'wz=+0.4', node.drive(0.0, 0.0, 0.4, 2.0), ('dyaw', 1))
    report('spin right', 'wz=-0.4', node.drive(0.0, 0.0, -0.4, 2.0), ('dyaw', -1))

    # deadband probe: how small a command still turns the wheels
    for v in (0.02, 0.03, 0.05):
        res = node.drive(v, 0.0, 0.0, 3.0)
        if res:
            print(f'deadband vx={v:<5} dx per 3 s = {res[0]:+.3f} m '
                  f'({res[0] / 3.0 * 100:.1f} cm/s)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
