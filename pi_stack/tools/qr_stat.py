#!/usr/bin/env python3
"""How reliably does the plate decode from where the robot is standing?"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Stat(Node):
    def __init__(self):
        super().__init__('qr_stat')
        self.texts = []
        self.geos = []
        self.create_subscription(String, '/qr_detected', self.on_t, 10)
        self.create_subscription(String, '/qr_detection', self.on_g, 10)

    def on_t(self, msg):
        self.texts.append((time.time(), msg.data))

    def on_g(self, msg):
        try:
            self.geos.append(json.loads(msg.data))
        except Exception:
            pass


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    rclpy.init()
    node = Stat()
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.2)
    n = len(node.texts)
    print('%d payloads in %.0f s  -> %.1f per second' % (n, secs, n / secs))
    seen = {}
    for _, d in node.texts:
        seen[d] = seen.get(d, 0) + 1
    print('payloads:', seen)
    if node.geos:
        px = sorted(g.get('size_px', 0.0) for g in node.geos)
        fw = sorted(g.get('fwd', 0.0) for g in node.geos)
        lf = sorted(g.get('left', 0.0) for g in node.geos)
        mid = len(px) // 2
        print('size_px  min %.1f  median %.1f  max %.1f' % (px[0], px[mid], px[-1]))
        print('fwd      min %.3f  median %.3f  max %.3f  (spread %.0f mm)'
              % (fw[0], fw[mid], fw[-1], (fw[-1] - fw[0]) * 1000))
        print('left     min %+.3f median %+.3f max %+.3f'
              % (lf[0], lf[mid], lf[-1]))
        print('implied code side if the distance is right: %.1f mm'
              % (fw[mid] * px[mid] / 991.0 * 1000))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
