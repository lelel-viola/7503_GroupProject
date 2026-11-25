#!/usr/bin/env python3
"""Work out the printed code size from geometry alone.

The camera distance is unknown, but the *change* in distance is not: the wheel
encoders measure it.  Backing up by a known amount makes the code shrink on
screen, and

    k = dx * (p1 * p2) / (p1 - p2)      with  k = fx * side
    side = k / fx

needs no tape measure.  Only the back-up itself has to be safe, so the rear
corridor is checked first.
"""
import math
import sys
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, '/home/rsi-bd-11/7503_GroupProject/pi_stack/src/qr_scanner')
from qr_scanner.decoder import decode_qr_ex  # noqa: E402

FX = 991.0
FRAME_ANGLE = math.radians(109.0)


class Cam(Node):
    def __init__(self):
        super().__init__('qr_cal')
        self.bridge = CvBridge()
        self.widths = []
        self.last = 0.0
        self.create_subscription(Image, '/camera/image_raw', self.on_img,
                                 qos_profile_sensor_data)

    def on_img(self, msg):
        now = time.time()
        if now - self.last < 0.12:
            return
        self.last = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        text, corners = decode_qr_ex(frame, 480)
        if text and corners is not None:
            pts = np.asarray(corners, float)
            self.widths.append(float(np.max(pts[:, 0]) - np.min(pts[:, 0])))

    def median_width(self, secs=4.0):
        self.widths = []
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.widths:
            return None
        w = sorted(self.widths)
        return w[len(w) // 2]


def main():
    delta = float(sys.argv[1]) if len(sys.argv) > 1 else 0.15
    rclpy.init()
    cam = Cam()
    p1 = cam.median_width(5.0)
    if p1 is None:
        print('no code in view right now')
        return 1
    print('before: %.1f px' % p1)

    import subprocess
    cmd = ['python3', 'tools/drive_dist.py', '--dist', '%.3f' % delta,
           '--sign', '-1', '--speed', '0.06']
    print('backing up %.2f m ...' % delta)
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
    for line in (out.stdout or '').splitlines()[-4:]:
        print('  ' + line)
    time.sleep(1.0)

    p2 = cam.median_width(5.0)
    if p2 is None:
        print('lost the code after the back-up')
        return 1
    print('after : %.1f px' % p2)
    if p1 - p2 < 3.0:
        print('too little change to measure (%.1f px)' % (p1 - p2))
        return 1
    k = delta * (p1 * p2) / (p1 - p2)
    print('camera to plate: %.3f m before, %.3f m after'
          % (k / p1, k / p2))
    print('printed code side: %.1f mm' % (k / FX * 1000.0))
    cam.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
