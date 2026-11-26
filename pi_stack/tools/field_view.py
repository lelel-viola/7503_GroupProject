"""Draw one scan in field coordinates, with the field rectangle and racks on top.

If the walls land on the drawn boundary the blueprint frame is the room frame.
If they sit outside it, the room is a different rectangle and the mission needs
a room->field calibration before any wall matching can be trusted.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from PIL import Image, ImageDraw

W, H = 3.02, 2.00
RACKS = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
         'C': (1.314, 1.695), 'D': (1.922, 0.368)}
POSTS = {'START': (2.46, 0.64), 'END': (0.76, 0.34)}
MIRROR = False      # the sensor is mounted upside down: beam angles run backwards
SCALE = 260          # px per metre
PADX = 100
PADY = 100


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/field_view.png'
    px = float(sys.argv[2]) if len(sys.argv) > 2 else 2.72
    py = float(sys.argv[3]) if len(sys.argv) > 3 else 1.00
    pyaw = math.radians(float(sys.argv[4]) if len(sys.argv) > 4 else 180.0)
    global MIRROR
    MIRROR = bool(int(sys.argv[5])) if len(sys.argv) > 5 else False

    rclpy.init()
    node = Node('field_view')
    buf = Buffer()
    TransformListener(buf, node)
    store = {'pts': None}

    def on_scan(msg):
        if store['pts'] is not None:
            return
        try:
            tf = buf.lookup_transform('base_link', 'lidar', rclpy.time.Time())
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        psi = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(psi), math.sin(psi)
        cf, sf = math.cos(pyaw), math.sin(pyaw)
        pts = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not (0.14 <= r <= 3.40):
                continue
            a = msg.angle_min + i * msg.angle_increment
            bx = r * math.cos(a)
            by = r * math.sin(a)
            bxx = c * bx - s * by + t.x
            byy = s * bx + c * by + t.y
            if MIRROR:
                byy = -byy
            fx = px + cf * bxx - sf * byy
            fy = py + sf * bxx + cf * byy
            pts.append((fx, fy, r))
        store['pts'] = pts

    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(LaserScan, '/scan', on_scan, qos)
    t0 = time.time()
    while store['pts'] is None and time.time() - t0 < 15.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    pts = store['pts'] or []

    iw = int(W * SCALE) + 2 * PADX
    ih = int(H * SCALE) + 2 * PADY
    img = Image.new('RGB', (iw, ih), (255, 255, 255))
    d = ImageDraw.Draw(img)

    def sx(x):
        return PADX + x * SCALE

    def sy(y):
        return ih - PADY - y * SCALE

    # 0.5 m grid
    for g in range(0, 4):
        d.line([(sx(g * 0.5), sy(0)), (sx(g * 0.5), sy(H))], fill=(235, 235, 240))
    for g in range(0, 5):
        d.line([(sx(0), sy(g * 0.5)), (sx(W), sy(g * 0.5))], fill=(235, 235, 240))
    d.rectangle([sx(0), sy(H), sx(W), sy(0)], outline=(0, 0, 0), width=3)
    for name, (rx, ry) in RACKS.items():
        d.rectangle([sx(rx - 0.30), sy(ry + 0.30), sx(rx + 0.30), sy(ry - 0.30)],
                    outline=(200, 0, 0), width=2)
        d.text((sx(rx) - 4, sy(ry) - 4), name, fill=(200, 0, 0))
    for name, (pxx, pyy) in POSTS.items():
        d.rectangle([sx(pxx - 0.06), sy(pyy + 0.06), sx(pxx + 0.06), sy(pyy - 0.06)],
                    outline=(0, 0, 220), width=2)
        d.text((sx(pxx) + 6, sy(pyy) + 2), name, fill=(0, 0, 220))

    for fx, fy, r in pts:
        col = (255, 140, 0) if r < 0.30 else (0, 140, 60)
        d.ellipse([sx(fx) - 2, sy(fy) - 2, sx(fx) + 2, sy(fy) + 2], fill=col)
    # the chassis
    d.line([(sx(px), sy(py)),
            (sx(px + 0.25 * math.cos(pyaw)), sy(py + 0.25 * math.sin(pyaw)))],
           fill=(200, 0, 200), width=3)

    d.text((10, 8), 'one scan in FIELD coordinates, pad (%.2f, %.2f, %.0f deg); '
                    '%d beams; black = field edge' % (px, py, math.degrees(pyaw), len(pts)),
           fill=(0, 0, 0))
    img.save(out)
    print('wrote %s  (%d beams)' % (out, len(pts)))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
