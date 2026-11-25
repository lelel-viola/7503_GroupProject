#!/usr/bin/env python3
"""Measure what the QR reader can actually see on this robot.

Two halves:

  --synthetic   draw the same code at a series of pixel widths and find the
                smallest one that still decodes.  That number, divided into
                fx * qr_side, is the real maximum reading distance.
  --live        watch /camera/image_raw and report every payload it decodes,
                its size on screen and the distance the node would report.

Run it on the Pi, with the camera already up:

    python3 tools/qr_probe.py --synthetic
    python3 tools/qr_probe.py --live --secs 8
"""

import argparse
import math
import sys
import time

import numpy as np

try:
    import cv2
except Exception as exc:  # pragma: no cover
    print('no cv2:', exc)
    raise SystemExit(1)

sys.path.insert(0, __file__.rsplit('/tools/', 1)[0] + '/src/qr_scanner')
try:
    from qr_scanner.decoder import decode_qr_ex
except Exception:
    decode_qr_ex = None


SIDE = 0.05          # printed code side, metres (launch default)
FX = 991.0           # frame width / 2 / tan(hfov/2) with the hfov fallback


def make_code(text, px):
    """A QR image of the given payload, scaled to px pixels wide."""
    enc = cv2.QRCodeEncoder_create()
    code = enc.encode(text)
    if code is None or code.size == 0:
        return None
    return cv2.resize(code, (px, px), interpolation=cv2.INTER_NEAREST)


def synthetic():
    if decode_qr_ex is None:
        print('cannot import qr_scanner.decoder from this directory')
        return 1
    print('smallest decodable code, 640x480 frame, max_width 320 / 640')
    print(' %5s  %5s  %5s   %s' % ('px', '@320', '@640', 'implied max range @320'))
    best = None
    for px in (14, 18, 22, 26, 30, 36, 44, 52, 64, 80, 110, 160):
        canvas = np.full((480, 640, 3), 160, np.uint8)
        code = make_code('A', px)
        if code is None:
            print('encoder produced nothing')
            return 1
        x0 = (640 - px) // 2
        y0 = (480 - px) // 2
        canvas[y0:y0 + px, x0:x0 + px] = cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)
        ok320 = decode_qr_ex(canvas, 320)[0]
        ok640 = decode_qr_ex(canvas, 640)[0]
        rng = FX * SIDE / px
        print(' %5d  %5s  %5s   %.2f m' % (px, 'ok' if ok320 else '-',
                                           'ok' if ok640 else '-', rng))
        if ok320 and best is None:
            best = px
    if best:
        print('\nreads down to %d px wide -> %.2f m with a %.0f mm code'
              % (best, FX * SIDE / best, SIDE * 1000))
    return 0


def live(secs):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge

    class Probe(Node):
        def __init__(self):
            super().__init__('qr_probe')
            self.bridge = CvBridge()
            self.n = 0
            self.hits = 0
            self.seen = {}
            self.last = 0.0
            self.create_subscription(Image, '/camera/image_raw', self.on_img,
                                     qos_profile_sensor_data)

        def on_img(self, msg):
            now = time.time()
            if now - self.last < 0.2:
                return
            self.last = now
            try:
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except Exception:
                return
            self.n += 1
            if decode_qr_ex is None:
                return
            text, corners = decode_qr_ex(frame, 320)
            if not text:
                return
            self.hits += 1
            px = 0.0
            if corners is not None:
                pts = np.asarray(corners, float)
                px = float(np.max(pts[:, 0]) - np.min(pts[:, 0]))
            dist = FX * SIDE / px if px > 0 else 0.0
            self.seen[text] = self.seen.get(text, 0) + 1
            print('  %-10s width %5.1f px  -> %.2f m' % (text, px, dist))
            return

    rclpy.init()
    node = Probe()
    t0 = time.time()
    try:
        while time.time() - t0 < secs:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print('\n%d frames looked at, %d decoded, payloads %s'
          % (node.n, node.hits, node.seen or 'none'))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--synthetic', action='store_true')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--secs', type=float, default=8.0)
    args = ap.parse_args()
    if not args.synthetic and not args.live:
        args.synthetic = True
    if args.synthetic:
        rc = synthetic()
        if rc or not args.live:
            return rc
    if args.live:
        return live(args.secs)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
