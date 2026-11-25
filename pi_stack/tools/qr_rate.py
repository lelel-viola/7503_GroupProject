#!/usr/bin/env python3
"""Same camera frames, decoded at 320 and at 640 wide, side by side.

This is the argument for the launch setting: if the code is small on screen,
downscaling to 320 throws away the modules the detector needs.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

sys.path.insert(0, '/home/rsi-bd-11/7503_GroupProject/pi_stack/src/qr_scanner')
from qr_scanner.decoder import decode_qr_ex  # noqa: E402


class Rate(Node):
    def __init__(self):
        super().__init__('qr_rate')
        self.bridge = CvBridge()
        self.n = 0
        self.ok = {320: 0, 640: 0}
        self.px = []
        self.last = 0.0
        self.t = {320: 0.0, 640: 0.0}
        self.create_subscription(Image, '/camera/image_raw', self.on_img,
                                 qos_profile_sensor_data)

    def on_img(self, msg):
        now = time.time()
        if now - self.last < 0.15:
            return
        self.last = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        self.n += 1
        for w in (320, 640):
            t0 = time.time()
            text, corners = decode_qr_ex(frame, w)
            self.t[w] += time.time() - t0
            if text:
                self.ok[w] += 1
                if w == 640 and corners is not None:
                    import numpy as np
                    pts = np.asarray(corners, float)
                    self.px.append(float(np.max(pts[:, 0]) - np.min(pts[:, 0])))


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    rclpy.init()
    node = Rate()
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.2)
    n = max(1, node.n)
    print('%d frames in %.0f s' % (node.n, secs))
    for w in (320, 640):
        print('  max_width %3d : %2d/%2d decoded (%.0f %%)   %.0f ms per frame'
              % (w, node.ok[w], n, 100.0 * node.ok[w] / n, 1000.0 * node.t[w] / n))
    if node.px:
        px = sorted(node.px)
        print('  code width on screen: %.1f px (median of %d)' % (px[len(px) // 2], len(px)))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
