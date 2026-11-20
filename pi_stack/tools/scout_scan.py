#!/usr/bin/env python3
"""Drive a virtual base around the field so slam_toolbox can map it.

Used together with `fake_base` (perfect odometry) and `fake_lidar` (rays cast
against the known field + rack geometry): the pair turns an off-site desk into
a mapping rehearsal that produces the map a real sweep would.

The path is a perimeter loop plus one crossing at y = 1.05 m, chosen so the
robot never enters a rack footprint (racks occupy y 0.15-0.80 and 1.28-1.79 at
x 1.07-2.01); with an 8 m range and 0.5 m walls that is more than enough
coverage.  Yaw is held at zero, so body and world axes coincide and the
controller can be a plain proportional law on `linear.x` / `linear.y`.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

WAYPOINTS = [
    (2.90, 0.30),
    (2.90, 1.70),
    (0.30, 1.70),
    (0.30, 1.05),
    (2.90, 1.05),
]


class Scout(Node):
    def __init__(self):
        super().__init__('scout_scan')
        self.declare_parameter('vmax', 0.18)
        self.declare_parameter('gain', 1.2)
        self.declare_parameter('tolerance', 0.06)
        self.declare_parameter('leg_timeout', 45.0)

        self._vmax = float(self.get_parameter('vmax').value)
        self._gain = float(self.get_parameter('gain').value)
        self._tol = float(self.get_parameter('tolerance').value)
        self._leg_timeout = float(self.get_parameter('leg_timeout').value)

        self._pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_timer(0.05, self._tick)

        self._pose = None
        self._index = 0
        self._leg_start = None
        self.get_logger().info(f'scout: {len(WAYPOINTS)} waypoints')

    def _on_odom(self, msg: Odometry):
        pos = msg.pose.pose.position
        quat = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (quat.w * quat.z + quat.x * quat.y),
                         1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z))
        self._pose = (pos.x, pos.y, yaw)

    def _publish(self, vx, vy, wz=0.0):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self._pub.publish(msg)

    def _tick(self):
        if self._pose is None:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self._leg_start is None:
            self._leg_start = now

        if self._index >= len(WAYPOINTS):
            self._publish(0.0, 0.0)
            self.get_logger().info('scout: done')
            rclpy.shutdown()
            return

        gx, gy = WAYPOINTS[self._index]
        ex, ey = gx - self._pose[0], gy - self._pose[1]
        # The base starts facing -x (yaw pi), so the proportional law has to
        # act on velocity demands in the *body* frame, not the map frame.
        c, s = math.cos(self._pose[2]), math.sin(self._pose[2])
        ex, ey = c * ex + s * ey, -s * ex + c * ey
        if math.hypot(ex, ey) < self._tol or now - self._leg_start > self._leg_timeout:
            self.get_logger().info(
                f'scout: reached ({self._pose[0]:.2f}, {self._pose[1]:.2f}) '
                f'-> waypoint {self._index + 1}/{len(WAYPOINTS)}')
            self._index += 1
            self._leg_start = now
            self._publish(0.0, 0.0)
            return

        vx = max(-self._vmax, min(self._vmax, self._gain * ex))
        vy = max(-self._vmax, min(self._vmax, self._gain * ey))
        self._publish(vx, vy)


def main():
    rclpy.init()
    node = Scout()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
