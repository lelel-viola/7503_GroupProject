#!/usr/bin/env python3
"""Chessboard calibration for the Pi Camera Module 3 on the 7503 robot.

Why: ``camera_ros`` publishes a CameraInfo with an all-zero K until somebody
gives it a calibration file, and ``qr_node`` then falls back to ``hfov = 1.0 rad``
(57 deg) while the CM3 is ~66 deg.  That makes every distance the QR node reports
~15 % too large, which is exactly the quantity the docking controller servos on.

Two steps, both on the Pi:

    # 1) wave the printed board in front of the camera (30-40 good views)
    python3 pi_stack/tools/camera_calibrate.py --capture 40

    # 2) fit K and D, write the file camera_ros reads by default
    python3 pi_stack/tools/camera_calibrate.py --calibrate

The result goes to ``~/.ros/camera_info/camera.yaml``, which is camera_ros'
default ``camera_info_url``, so nothing else has to change: restart the camera
node and ``/camera/camera_info`` carries real intrinsics.

The board is ``assets/calibration/chessboard_9x6_25mm_A4.png``: 9x6 inner
corners, 25.0 mm squares, A4.  Print at 100 % and check one square with a ruler
--- every distance below is scaled by that number, so a 24 mm square that was
printed as 25 mm quietly biases the focal length by 4 %.
"""

import argparse
import glob
import math
import os
import sys
import time

import cv2
import numpy as np

COLS, ROWS = 9, 6          # inner corners; --board 7x5 for the on-screen board
SQUARE_MM = 25.0
OUT_DIR = os.path.expanduser('~/dase7503/calib')
DEFAULT_OUT = os.path.expanduser('~/.ros/camera_info/camera.yaml')


def board_points(cols=COLS, rows=ROWS, square_mm=SQUARE_MM):
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    return objp * (square_mm / 1000.0)


def find_corners(gray, cols=COLS, rows=ROWS, downscale=1):
    """Detect the board, optionally on a downscaled copy.

    ``findChessboardCorners`` is by far the heaviest thing this tool does, and it
    scales with pixel count.  On the Pi a 640x480 detect every frame already pins
    the cores -- enough to brown out a marginal supply (see FIX_NOTES section 28).
    Detecting on half or a third of the image and mapping the corners back keeps
    the accuracy (cornerSubPix still runs at full resolution) and cuts the cost by
    4x or 9x.
    """
    flags = (cv2.CALIB_CB_ADAPTIVE_THRESH
             | cv2.CALIB_CB_NORMALIZE_IMAGE
             | cv2.CALIB_CB_FAST_CHECK)
    small, scale = gray, 1.0
    if downscale > 1:
        h, w = gray.shape
        small = cv2.resize(gray, (max(64, w // downscale), max(48, h // downscale)),
                           interpolation=cv2.INTER_AREA)
        scale = w / float(small.shape[1])
    ok, corners = cv2.findChessboardCorners(small, (cols, rows), flags)
    if not ok:
        return None
    if scale != 1.0:
        corners = corners * scale
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)


def capture(count, topic, stride, cols=COLS, rows=ROWS, timeout=180.0, downscale=1):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    os.makedirs(OUT_DIR, exist_ok=True)
    for old in glob.glob(os.path.join(OUT_DIR, 'frame_*.png')):
        os.remove(old)

    rclpy.init()
    node = Node('camera_calibrate')
    bridge = CvBridge()
    state = {'saved': 0, 'seen': 0}

    def on_image(msg):
        if state['saved'] >= count:
            return
        state['seen'] += 1
        if state['seen'] % stride:
            return
        frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = find_corners(gray, cols, rows, downscale)
        if corners is None:
            return
        # reject views that are too small in frame: their corners are imprecise.
        # NB: contourArea over the raw corner list is wrong -- findChessboardCorners
        # returns corners in a zig-zag row order, so the implicit polygon
        # self-intersects and collapses to ~0.3 % even when the board fills the
        # frame (measured on real frames: 0.27-0.31 % vs the real ~30 %).  Take the
        # convex hull instead.
        hull = cv2.convexHull(corners.reshape(-1, 1, 2).astype(np.float32))
        area = cv2.contourArea(hull)
        if area < 0.02 * frame.shape[0] * frame.shape[1]:
            return
        path = os.path.join(OUT_DIR, f'frame_{state["saved"]:03d}.png')
        cv2.imwrite(path, frame)
        state['saved'] += 1
        print(f'[{state["saved"]}/{count}] board found ({area / (frame.shape[0] * frame.shape[1]) * 100:.0f} % of frame) -> {path}',
              flush=True)

    node.create_subscription(Image, topic, on_image, 10)
    print(f'listening on {topic}; move the board around: near, far, tilted, corners, '
          f'and keep it fully inside the image', flush=True)
    t0 = time.time()
    while rclpy.ok() and state['saved'] < count and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    print(f'saved {state["saved"]} views in {time.time() - t0:.0f} s')
    return 0 if state['saved'] >= 8 else 1


def calibrate(image_dir, out, square_mm, cols=COLS, rows=ROWS, downscale=1):
    files = sorted(glob.glob(os.path.join(image_dir, 'frame_*.png')))
    if len(files) < 5:
        print(f'need at least 5 views in {image_dir}, found {len(files)}')
        return 1
    objp = board_points(cols, rows, square_mm)
    obj_points, img_points = [], []
    size = None
    for path in files:
        frame = cv2.imread(path)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = find_corners(gray, cols, rows, downscale)
        if corners is None:
            print(f'skip {os.path.basename(path)}: board not found any more')
            continue
        size = (gray.shape[1], gray.shape[0])
        obj_points.append(objp)
        img_points.append(corners)

    if len(obj_points) < 5:
        print(f'only {len(obj_points)} usable views')
        return 1

    rms, k, dist, _, _ = cv2.calibrateCamera(
        obj_points, img_points, size, None, None,
        flags=cv2.CALIB_FIX_K3)

    fx, fy = k[0, 0], k[1, 1]
    cx, cy = k[0, 2], k[1, 2]
    hfov = 2.0 * math.atan(size[0] / (2.0 * fx))
    vfov = 2.0 * math.atan(size[1] / (2.0 * fy))
    print(f'views      : {len(obj_points)}')
    print(f'image size : {size[0]} x {size[1]}')
    print(f'fx, fy     : {fx:.2f}, {fy:.2f}')
    print(f'cx, cy     : {cx:.2f}, {cy:.2f}')
    print(f'distortion : {dist.ravel()}')
    print(f'HFOV       : {math.degrees(hfov):.1f} deg   (qr_node fallback was 57.3 deg)')
    print(f'VFOV       : {math.degrees(vfov):.1f} deg   (sim harness assumes 52 deg)')
    print(f'RMS reprojection error: {rms:.3f} px  '
          f'{"OK" if rms < 0.6 else "HIGH - reshoot with sharper views"}')

    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as fh:
        fh.write(f'image_width: {size[0]}\nimage_height: {size[1]}\n')
        fh.write('camera_name: camera\n')
        fh.write('camera_matrix:\n  rows: 3\n  cols: 3\n  data: ['
                 + ', '.join(f'{v:.6f}' for v in k.ravel()) + ']\n')
        fh.write('distortion_model: plumb_bob\n')
        fh.write(f'distortion_coefficients:\n  rows: 1\n  cols: {dist.size}\n  data: ['
                 + ', '.join(f'{v:.6f}' for v in dist.ravel()) + ']\n')
        fh.write('rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n')
        fh.write('projection_matrix:\n  rows: 3\n  cols: 4\n  data: ['
                 + f'{fx:.6f}, 0, {cx:.6f}, 0, 0, {fy:.6f}, {cy:.6f}, 0, 0, 0, 1, 0]\n')
    print(f'wrote {out}')
    print('restart the camera node; /camera/camera_info then carries this K/D')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--capture', type=int, metavar='N',
                    help='collect up to N good views from the live camera')
    ap.add_argument('--calibrate', action='store_true', help='fit K/D from the saved views')
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--stride', type=int, default=3,
                    help='only look at every Nth frame (default 3)')
    ap.add_argument('--timeout', type=float, default=180.0,
                    help='give up after this many seconds of waving (default 180)')
    ap.add_argument('--downscale', type=int, default=1,
                    help='detect the board on a 1/N copy (2 or 3 cuts CPU 4-9x; '
                         'corners are refined at full resolution)')
    ap.add_argument('--dir', default=OUT_DIR, help='where the views live')
    ap.add_argument('--out', default=DEFAULT_OUT, help='camera_info YAML to write')
    ap.add_argument('--square-mm', type=float, default=SQUARE_MM,
                    help='measured square size; fix it if the print or the screen was scaled')
    ap.add_argument('--board', default='9x6',
                    help='inner corners as COLSxROWS (9x6 = A4 sheet, 7x5 = on-screen board)')
    args = ap.parse_args()
    cols, _, rows = args.board.lower().partition('x')
    cols, rows = int(cols), int(rows)
    if args.capture:
        return capture(args.capture, args.topic, max(1, args.stride), cols, rows,
                       args.timeout, max(1, args.downscale))
    if args.calibrate:
        return calibrate(args.dir, args.out, args.square_mm, cols, rows, max(1, args.downscale))
    ap.print_help()
    return 2


if __name__ == '__main__':
    sys.exit(main())
