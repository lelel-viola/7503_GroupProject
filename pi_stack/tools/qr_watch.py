#!/usr/bin/env python3
"""Watch /qr_detected and /qr_detection the way the mission does."""
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Watch(Node):
    def __init__(self):
        super().__init__('qr_watch')
        self.text = []
        self.geo = []
        self.create_subscription(String, '/qr_detected', self.on_text, 10)
        self.create_subscription(String, '/qr_detection', self.on_geo, 10)

    def on_text(self, msg):
        self.text.append((time.time(), msg.data))

    def on_geo(self, msg):
        self.geo.append((time.time(), msg.data))


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
    rclpy.init()
    node = Watch()
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.2)
    print('/qr_detected  : %d messages' % len(node.text))
    for t, d in node.text[-4:]:
        print('   %.1fs  %s' % (t - t0, d))
    print('/qr_detection : %d messages' % len(node.geo))
    for t, d in node.geo[-2:]:
        print('   %.1fs  %s' % (t - t0, d))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
