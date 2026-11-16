#!/usr/bin/env python3
"""Feed a synthetic camera frame to the real qr_node and read /qr_detection back.

This is the only test that uses a real ROS 2 graph rather than the fake one in
`tests/sim_harness.py`: a real `qr_scanner` process, real DDS discovery, real
`sensor_msgs/Image` / `CameraInfo` / `std_msgs/String` serialisation.  Everything the
fake harness stubs out (QoS compatibility, message fields, cv_bridge) is exercised.

    # terminal 1
    source /opt/ros/humble/setup.bash
    cd ~/7503_GroupProject/pi_stack && export PYTHONPATH=$PWD/src/qr_scanner:$PYTHONPATH
    python3 -m qr_scanner.qr_node

    # terminal 2
    source /opt/ros/humble/setup.bash
    python3 tools/publish_fake_qr.py --text RACKA_4X6M

It exits 0 when a detection arrives and prints the JSON the game manager would dock on.

Requirements (see docs/ros_graph_check.md - the apt OpenCV on 22.04 cannot do this):
    pip3 install --user "numpy<2" "opencv-contrib-python==4.10.0.84"
"""
import argparse
import json
import math
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

W, H, HFOV = 640, 480, 1.0
FX = (W / 2) / math.tan(HFOV / 2)


def render_plate(text, px):
    """Black-on-white QR, quiet zone included, scaled to `px` pixels wide."""
    if not hasattr(cv2, 'QRCodeEncoder'):
        sys.exit('cv2 has no QRCodeEncoder: install opencv-contrib-python (see the docstring)')
    code = cv2.QRCodeEncoder.create().encode(text)[2:-2, 2:-2]
    code = np.where(code > 127, 255, 0).astype(np.uint8)
    pad = np.pad(code, 4, constant_values=255)
    size = code.shape[0] + 8
    return cv2.resize(pad, (px, px), interpolation=cv2.INTER_NEAREST), size


class PlatePublisher(Node):
    def __init__(self, args):
        super().__init__('fake_qr_plate')
        qos = QoSProfile(depth=5)
        self.pub = self.create_publisher(Image, '/camera/image_raw', qos)
        self.info = self.create_publisher(CameraInfo, '/camera/camera_info', qos)
        self.create_subscription(String, '/qr_detection', self.on_det, 10)
        self.create_subscription(String, '/qr_detected', self.on_text, 10)

        if args.plate:
            grey = cv2.imread(args.plate, cv2.IMREAD_GRAYSCALE)
            if grey is None:
                sys.exit(f'cannot read {args.plate}')
            plate = cv2.resize(grey, (args.plate_px, args.plate_px),
                               interpolation=cv2.INTER_AREA)
            modules = 0
        else:
            plate, modules = render_plate(args.text, args.plate_px)

        self.offset_px = args.offset_px
        self.qr_side = args.qr_side
        self.frame = np.full((H, W, 3), args.background, np.uint8)
        x0 = W // 2 + args.offset_px - args.plate_px // 2
        y0 = H // 2 - args.plate_px // 2
        self.frame[y0:y0 + args.plate_px, x0:x0 + args.plate_px] = \
            cv2.cvtColor(plate, cv2.COLOR_GRAY2BGR)
        self.got, self.texts, self.done = [], [], False
        # qr_node measures the CODE (no quiet zone) in pixels, so compare against the
        # code width, not the printed plate width.
        code_px = args.plate_px * (modules - 8) / modules if modules else args.plate_px
        self.expected_fwd = FX * args.qr_side / code_px
        self.get_logger().info(f'plate {args.plate_px} px wide, {modules} modules, '
                               f'expected fwd ~{self.expected_fwd:.3f} m')
        self.create_timer(1.0 / args.rate, self.publish)
        self.deadline = self.get_clock().now().nanoseconds / 1e9 + args.timeout
        self.create_timer(0.5, self.watchdog)

    def publish(self):
        m = Image()
        m.header.frame_id = 'camera_optical'
        m.height, m.width = H, W
        m.encoding, m.step, m.is_bigendian = 'bgr8', W * 3, False
        m.data = self.frame.tobytes()
        self.pub.publish(m)
        ci = CameraInfo()
        ci.header.frame_id = 'camera_optical'
        ci.height, ci.width = H, W
        ci.k = [FX, 0.0, W / 2.0, 0.0, FX, H / 2.0, 0.0, 0.0, 1.0]
        ci.p = [FX, 0.0, W / 2.0, 0.0, 0.0, FX, H / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info.publish(ci)

    def on_text(self, msg):
        self.texts.append(msg.data)

    def on_det(self, msg):
        self.got.append(msg.data)
        det = json.loads(msg.data)
        err = abs(det['fwd'] - self.expected_fwd)
        print(f'detection: {det}')
        print(f'  expected fwd ~{self.expected_fwd:.3f} m, got {det["fwd"]:.3f} m '
              f'(err {err * 100:.1f} cm)')
        # "left" is + towards the robot's left, so a plate drawn at a negative (rightward)
        # pixel offset must come back with a positive left.
        print(f'  expected left {-self.offset_px / FX * self.expected_fwd:+.3f} m, '
              f'got {det["left"]:+.3f} m')
        self.done = True

    def watchdog(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now > self.deadline:
            self.done = True
            if not self.got:
                print('no /qr_detection within the timeout - is qr_node running?'
                      ' (apt OpenCV has no QUIRC, see docs/ros_graph_check.md)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--text', default='RACKA_4X6M')
    ap.add_argument('--plate', help='use this PNG instead of rendering the text')
    ap.add_argument('--plate-px', type=int, default=60)
    ap.add_argument('--offset-px', type=int, default=-30,
                    help='plate centre offset from the optical axis, + is right')
    ap.add_argument('--qr-side', type=float, default=0.05, help='printed code size, m')
    ap.add_argument('--rate', type=float, default=10.0)
    ap.add_argument('--timeout', type=float, default=20.0)
    ap.add_argument('--background', type=int, default=40)
    args = ap.parse_args()

    rclpy.init()
    node = PlatePublisher(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    if node.got:
        print('  /qr_detected text topic:', node.texts[:3] or '(not yet - it lags the JSON)')
    return 0 if node.got else 1


if __name__ == '__main__':
    sys.exit(main())
