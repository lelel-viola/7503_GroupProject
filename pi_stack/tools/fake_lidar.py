#!/usr/bin/env python3
"""Synthetic LaserScan of the game field, for mapping rehearsals off-site.

The real MS200 sees whatever room the robot is standing in, so sweeping it on a
desk cannot produce a map of the field.  This node casts rays against the known
field geometry instead -- four walls and the four cargo racks at their
`game_params.yaml` centres -- and publishes them as a normal `/scan` on the
pose reported by `/odom`.  Drive the (fake) base around and slam_toolbox builds
exactly the map a real sweep would, without leaving the lab.

It is a rehearsal tool: never start it next to the real driver, both write
/scan.  Geometry is the same model the offline simulator uses, so a map built
here matches `field.pgm` except that the racks are real obstacles.
"""

import math

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

RACK_DX = 0.14          # rack footprint, x (depth, faces the approach side)
RACK_DY = 0.35          # rack footprint, y (width along the shelf)
LIDAR_Z = 0.0648        # base_link -> lidar, CAR CAD 2026-11-18


def _segments(params, with_racks=True):
    """Return the field outline and rack footprints as (x0, y0, x1, y1)."""
    w = float(params.get('field_width', 3.02))
    h = float(params.get('field_height', 2.00))
    segs = [(0.0, 0.0, w, 0.0), (w, 0.0, w, h), (w, h, 0.0, h), (0.0, h, 0.0, 0.0)]
    if not with_racks:
        return segs
    for letter in ('a', 'b', 'c', 'd'):
        cx = params.get(f'rack_{letter}_cx')
        cy = params.get(f'rack_{letter}_cy')
        if cx is None or cy is None:
            continue
        x0, x1 = float(cx) - RACK_DX / 2, float(cx) + RACK_DX / 2
        y0, y1 = float(cy) - RACK_DY / 2, float(cy) + RACK_DY / 2
        segs += [(x0, y0, x1, y0), (x1, y0, x1, y1),
                 (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return segs


def _cast(px, py, dx, dy, segs, range_max):
    """Distance to the nearest segment along the ray, or range_max."""
    best = range_max
    for (ax, ay, bx, by) in segs:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        rx, ry = ax - px, ay - py
        t = (rx * ey - ry * ex) / den
        u = (rx * dy - ry * dx) / den
        if t > 1e-6 and 0.0 <= u <= 1.0 and t < best:
            best = t
    return best


class FakeLidar(Node):
    def __init__(self):
        super().__init__('fake_lidar')

        self.declare_parameter('params_file', '')
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('beams', 720)
        self.declare_parameter('range_min', 0.05)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('frame_id', 'lidar')
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('noise', 0.005)
        self.declare_parameter('publish_racks', True)
        self.declare_parameter('publish_tf', True)

        path = self.get_parameter('params_file').value
        params = {}
        if path:
            with open(path, 'r', encoding='utf-8') as handle:
                raw = yaml.safe_load(handle) or {}
            # game_params.yaml is a ROS parameter file:
            #   game_manager: {ros__parameters: {...}}
            if 'game_manager' in raw:
                raw = raw['game_manager'].get('ros__parameters', {})
            params = raw
        self._segments = _segments(
            params, bool(self.get_parameter('publish_racks').value))

        self._beams = int(self.get_parameter('beams').value)
        self._range_min = float(self.get_parameter('range_min').value)
        self._range_max = float(self.get_parameter('range_max').value)
        self._frame = self.get_parameter('frame_id').value
        self._noise = float(self.get_parameter('noise').value)
        self._pose = None

        self._pub = self.create_publisher(
            LaserScan, self.get_parameter('scan_topic').value, 10)
        self._tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value),
                          self._tick)

        self.get_logger().info(
            f'fake lidar: {self._beams} beams, {len(self._segments)} segments, '
            f'publishing /{self.get_parameter("scan_topic").value}')

    def _on_odom(self, msg: Odometry):
        pos = msg.pose.pose.position
        quat = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (quat.w * quat.z + quat.x * quat.y),
                         1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z))
        self._pose = (pos.x, pos.y, yaw)

    def _tick(self):
        if self._pose is None:
            return
        px, py, yaw = self._pose
        stamp = self.get_clock().now().to_msg()

        if self.get_parameter('publish_tf').value:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'base_link'
            tf.child_frame_id = self._frame
            tf.transform.translation.z = LIDAR_Z
            tf.transform.rotation.w = 1.0
            self._tf.sendTransform(tf)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self._frame
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2.0 * math.pi / self._beams
        scan.range_min = self._range_min
        scan.range_max = self._range_max
        ranges = []
        for i in range(self._beams):
            a = yaw + scan.angle_min + i * scan.angle_increment
            d = _cast(px, py, math.cos(a), math.sin(a),
                      self._segments, self._range_max)
            if d < self._range_max and self._noise > 0.0:
                d += self._noise * (0.5 - ((i * 37) % 100) / 100.0)
            ranges.append(max(self._range_min, min(self._range_max, d)))
        scan.ranges = ranges
        self._pub.publish(scan)


def main():
    rclpy.init()
    node = FakeLidar()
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
