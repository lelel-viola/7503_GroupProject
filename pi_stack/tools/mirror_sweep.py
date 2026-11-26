"""Find the lidar's mounting angle for the upside down sensor.

The beam order of an inverted lidar runs backwards.  That is a reflection, not a
rotation, so the mount angle has to be re-solved instead of reused: for every
candidate angle this script mirrors the beam angles, places the points in field
coordinates from a known robot pose, and counts how many of them fall on the
three partitions that were measured at the pad.  The angle with the most hits is
the one the TF should carry.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

PADX = float(sys.argv[1]) if len(sys.argv) > 1 else 2.72
PADY = float(sys.argv[2]) if len(sys.argv) > 2 else 1.00
PADYAW = math.radians(float(sys.argv[3]) if len(sys.argv) > 3 else 180.0)
MIRROR = bool(int(sys.argv[4])) if len(sys.argv) > 4 else True

# the partition rectangle measured at the pad, in field coordinates
EDGES = [('x', -0.12), ('y', -0.42), ('y', 2.32)]
TOL = 0.12

rclpy.init()
node = Node('mirror_sweep')


def score(pts, psi):
    """Points are in the sensor frame; psi turns them into base_link."""
    c, s = math.cos(psi), math.sin(psi)
    cf, sf = math.cos(PADYAW), math.sin(PADYAW)
    hits = 0
    for bx, by in pts:
        bxx = c * bx - s * by
        byy = s * bx + c * by
        if MIRROR:
            byy = -byy
        fx = PADX + cf * bxx - sf * byy
        fy = PADY + sf * bxx + cf * byy
        d = min(abs(fx - v) if ax == 'x' else abs(fy - v) for ax, v in EDGES)
        if d < TOL:
            hits += 1
    return hits


grab = {'p': None}


def on_scan(msg):
    if grab['p'] is not None:
        return
    pts = []
    for i, r in enumerate(msg.ranges):
        if not math.isfinite(r) or not (0.14 <= r <= 3.40):
            continue
        a = msg.angle_min + i * msg.angle_increment
        pts.append((r * math.cos(a), r * math.sin(a)))
    grab['p'] = pts


node.create_subscription(LaserScan, '/scan', on_scan,
                        QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
t0 = time.time()
while grab['p'] is None and time.time() - t0 < 15.0:
    rclpy.spin_once(node, timeout_sec=0.1)
pts = grab['p'] or []
print('mirror %s, %d points' % (MIRROR, len(pts)))

rows = []
for deg in range(0, 360, 5):
    rows.append((score(pts, math.radians(deg)), deg))
rows.sort(reverse=True)
print('best mount yaw candidates (mirror %s):' % MIRROR)
for hits, deg in rows[:8]:
    print('  %3d deg  %4d points on the partitions' % (deg, hits))
node.destroy_node()
rclpy.shutdown()
