#!/usr/bin/env python3
"""Save the live /map to a map_server style PGM + YAML pair.

`slam_toolbox` ships a map saver, and `nav2_map_server`'s map_saver_cli is the
usual route, but on this image it dies with "Failed to spin map subscription"
because it subscribes before slam_toolbox has published anything.  This reads
the latched topic directly and writes the two files itself.
"""
import argparse
import os
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser('~/maps/field'))
    ap.add_argument('--frame', default='map')
    args = ap.parse_args()

    rclpy.init()
    node = Node('map_save')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    got = {}

    def cb(msg):
        got['map'] = msg

    node.create_subscription(OccupancyGrid, args.frame, cb, qos)
    import time
    t0 = time.time()
    while time.time() - t0 < 10.0 and 'map' not in got:
        rclpy.spin_once(node, timeout_sec=0.2)

    if 'map' not in got:
        print('no /%s message in 10 s' % args.frame)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    m = got['map']
    w, h, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y

    # map_server convention: 0 = occupied, 254/255 = free, 205 = unknown.
    # OccupancyGrid rows start at the bottom-left, a PGM starts at the top-left.
    pixels = bytearray()
    for row in range(h - 1, -1, -1):
        base = row * w
        for col in range(w):
            v = m.data[base + col]
            if v < 0:
                pixels.append(205)
            elif v > 65:
                pixels.append(0)
            elif v < 25:
                pixels.append(254)
            else:
                pixels.append(205)

    base = os.path.expanduser(args.out)
    os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
    with open(base + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h))
        f.write(bytes(pixels))
    with open(base + '.yaml', 'w') as f:
        f.write('image: %s.pgm\n' % os.path.basename(base))
        f.write('mode: trilateral\n')
        f.write('resolution: %.6f\n' % res)
        f.write('origin: [%.6f, %.6f, 0.0]\n' % (ox, oy))
        f.write('negate: 0\n')
        f.write('occupied_thresh: 0.65\n')
        f.write('free_thresh: 0.25\n')

    known = sum(1 for v in m.data if v >= 0)
    print('saved %s.pgm  %dx%d @ %.3f m  origin (%.2f, %.2f)  known %d cells'
          % (base, w, h, res, ox, oy, known))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
