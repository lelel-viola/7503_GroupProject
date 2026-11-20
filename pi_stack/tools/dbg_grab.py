"""Grab N frames from /camera/image_raw and report chessboard detection on each.

Used when the capture tool sits at 0 frames: it tells us whether the problem is
"board not in view" or "detector parameters wrong", by saving every frame and
printing what findChessboardCorners sees for a few candidate board sizes.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Grabber(Node):
    def __init__(self, outdir, every_n, boards):
        super().__init__('dbg_grab')
        self.outdir = outdir
        self.every_n = every_n
        self.boards = boards
        self.seen = 0
        self.n = 0
        os.makedirs(outdir, exist_ok=True)
        self.create_subscription(Image, '/camera/image_raw', self.on_img,
                                 qos_profile_sensor_data)

    def on_img(self, msg):
        self.seen += 1
        if self.seen % self.every_n:
            return
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = buf.reshape(msg.height, msg.width, -1)
        if msg.encoding.lower().startswith('rgb'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        path = os.path.join(self.outdir, f'f_{self.n:03d}.png')
        cv2.imwrite(path, img)
        hits = []
        for cols, rows in self.boards:
            ok, _ = cv2.findChessboardCorners(img, (cols, rows),
                                              cv2.CALIB_CB_ADAPTIVE_THRESH +
                                              cv2.CALIB_CB_NORMALIZE_IMAGE +
                                              cv2.CALIB_CB_FAST_CHECK)
            hits.append(f'{cols}x{rows}:{"Y" if ok else "-"}')
        print(f'{self.n:03d} {msg.width}x{msg.height} ' + ' '.join(hits), flush=True)
        self.n += 1
        if self.n >= 12:
            raise SystemExit(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser('~/dase7503/debug'))
    ap.add_argument('--every', type=int, default=15)
    args = ap.parse_args()
    rclpy.init()
    node = Grabber(args.out, args.every, [(5, 3), (7, 5), (9, 6)])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    print(f'saved {node.n} frames to {args.out}', flush=True)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
