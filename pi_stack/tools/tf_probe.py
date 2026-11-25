#!/usr/bin/env python3
"""Is the odom -> base_link transform actually moving?

slam_toolbox places every scan with this transform.  If the publisher hands out
a stale copy, slam believes the robot is standing still while the room slides
past the lidar, and the map comes out as a starburst around one point.
"""

import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class Probe(Node):
    def __init__(self):
        super().__init__('tf_probe')
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.odom = None
        self.count = 0
        self.create_subscription(Odometry, '/odom_raw', self._on, 20)

    def _on(self, msg):
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.count += 1


def main():
    rclpy.init()
    node = Probe()
    t0 = time.time()
    while time.time() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    for i in range(6):
        t = node.buf.lookup_transform('odom', 'base_link', rclpy.time.Time())
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        print('t+%4.1f s  tf x %+8.3f y %+8.3f yaw %+7.1f   |  odom_raw x %s y %s  msgs %d'
              % (i * 0.5, tr.x, tr.y, math.degrees(yaw),
                 '%.3f' % node.odom[0] if node.odom else '-',
                 '%.3f' % node.odom[1] if node.odom else '-',
                 node.count))
        t_end = time.time() + 0.5
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
