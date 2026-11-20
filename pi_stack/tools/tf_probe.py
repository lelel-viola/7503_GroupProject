#!/usr/bin/env python3
"""Print a transform as `x y yaw` once, then exit.

    tf_probe.py map odom        ->  -0.03 0.01 0.212

Used by scan_map.sh to record the map -> odom correction slam_toolbox settled
on, so the saved pgm can be re-aligned with the field axes.
"""

import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    if len(sys.argv) < 3:
        raise SystemExit('usage: tf_probe.py TARGET SOURCE')
    target, source = sys.argv[1], sys.argv[2]

    rclpy.init()
    node = Node('tf_probe')
    buffer = Buffer()
    TransformListener(buffer, node)
    try:
        for _ in range(120):
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                tf = buffer.lookup_transform(target, source, Time())
            except Exception:                      # noqa: BLE001 - keep polling
                continue
            tr = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            print(f'{tr.x:.4f} {tr.y:.4f} {yaw:.4f}')
            return 0
        print('no transform', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
