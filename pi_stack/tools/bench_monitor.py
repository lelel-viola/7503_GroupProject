"""Record one bench run: pose, commands, lift, topic rates.  Writes two CSVs."""
import math
import os
import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan, Image

LOGDIR = os.path.expanduser('~/dase7503/logs')
RUN = os.path.join(LOGDIR, 'monitor.csv')
EVENTS = os.path.join(LOGDIR, 'events.csv')


class Mon(Node):
    def __init__(self):
        super().__init__('bench_monitor')
        self.state = ''
        self.cmd = (0.0, 0.0, 0.0)
        self.lift = ''
        self.pose = None
        self.n_odom = self.n_raw = self.n_scan = self.n_img = 0
        self.last_lift = None
        self.lift_marks = []
        self.t0 = None
        self.dist = 0.0
        self.prev = None
        os.makedirs(LOGDIR, exist_ok=True)
        self.f = open(RUN, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'x', 'y', 'yaw', 'state', 'vx_cmd', 'vy_cmd', 'wz_cmd',
                         'lift', 'scan', 'img', 'odom_raw'])
        self.ev = open(EVENTS, 'w', newline='')
        self.wev = csv.writer(self.ev)
        self.wev.writerow(['t', 'event'])

        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Odometry, '/odom_raw', self.on_raw, best)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 20)
        self.create_subscription(String, '/game_state', self.on_state, 20)
        self.create_subscription(String, '/lift_state', self.on_lift, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan, best)
        self.create_subscription(Image, '/camera/image_raw', self.on_img, best)
        self.create_timer(0.5, self.tick)
        self.get_logger().info('bench monitor up')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def mark(self, text):
        t = self.now()
        if self.t0 is None:
            self.t0 = t
        self.wev.writerow(['%.2f' % (t - self.t0), text])
        self.ev.flush()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        p = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        if self.prev is not None:
            self.dist += math.hypot(p[0] - self.prev[0], p[1] - self.prev[1])
        self.prev = p
        self.pose = p
        self.n_odom += 1

    def on_raw(self, m):
        self.n_raw += 1

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def on_state(self, m):
        if m.data != self.state:
            self.state = m.data
            self.mark('state ' + m.data)

    def on_lift(self, m):
        if m.data != self.last_lift:
            self.last_lift = m.data
            self.lift_marks.append((self.now(), m.data))
            self.mark('lift ' + m.data)
        self.lift = m.data

    def on_scan(self, m):
        self.n_scan += 1

    def on_img(self, m):
        self.n_img += 1

    def tick(self):
        if self.pose is None:
            return
        t = self.now()
        if self.t0 is None:
            self.t0 = t
        self.w.writerow(['%.2f' % (t - self.t0), '%.4f' % self.pose[0], '%.4f' % self.pose[1],
                         '%.4f' % self.pose[2], self.state,
                         '%.3f' % self.cmd[0], '%.3f' % self.cmd[1], '%.3f' % self.cmd[2],
                         self.lift, self.n_scan, self.n_img, self.n_raw])
        self.f.flush()


def main():
    rclpy.init()
    n = Mon()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        span = (n.now() - n.t0) if n.t0 else 1.0
        print(f'span {span:.1f}s  path {n.dist:.2f} m  odom {n.n_odom/span:.1f} Hz  '
              f'raw {n.n_raw/span:.1f} Hz  scan {n.n_scan/span:.1f} Hz  img {n.n_img/span:.1f} Hz')
        for t, v in n.lift_marks:
            print('lift', v, 'at', round(t - n.t0, 1))
        n.f.close()
        n.ev.close()


if __name__ == '__main__':
    main()
