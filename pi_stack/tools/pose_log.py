"""Log /odom to CSV for offline plotting.  Deliberately tiny: no drawing, no camera."""
import os
import csv
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
import math

OUT = os.path.expanduser(os.environ.get('POSE_CSV', '~/dase7503/logs/pose.csv'))


class PoseLog(Node):
    def __init__(self):
        super().__init__('pose_log')
        self.rows = 0
        os.makedirs(os.path.dirname(OUT), exist_ok=True)
        self.fh = open(OUT, 'w', newline='')
        self.w = csv.writer(self.fh)
        self.w.writerow(['t', 'x', 'y', 'yaw'])
        self.fh.flush()
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos)
        self.get_logger().info(f'logging /odom to {OUT}')

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        p = msg.pose.pose.position
        t = self.get_clock().now().nanoseconds * 1e-9
        self.w.writerow(['%.3f' % t, '%.4f' % p.x, '%.4f' % p.y, '%.4f' % yaw])
        self.rows += 1
        if self.rows % 25 == 0:
            self.fh.flush()


def main():
    rclpy.init()
    n = PoseLog()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.fh.flush()
        n.fh.close()


if __name__ == '__main__':
    main()
