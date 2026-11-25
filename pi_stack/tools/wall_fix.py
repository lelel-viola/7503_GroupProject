#!/usr/bin/env python3
"""Keep the robot where the blueprint says it is, using the walls the MS200 can see.

The wheel odometry drifts several centimetres per leg; the lidar does not.  Mounted
at the rear the scanner sees the back wall plus the two side walls, and those three
distances pin the pose down.

    learn --robot X Y YAW_DEG [--frames N]    # while parked at a known map pose
    run                                       # publish map -> odom, corrected

Lines are kept in the map frame, so `run` only has to answer "given where I think I
am, do the walls land where they should?"  Nothing here needs a full occupancy map.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros

WALLS = os.path.expanduser('~/maps/walls.json')
MIN_R = 0.40          # anything closer is the chassis
MAX_R = 4.00
SEG_DEG = 3.0         # split a run of beams when the bearing jumps this much
SEG_JUMP = 0.22       # ... or when the range jumps this much
SEG_MAX = 34          # a straight line is only straight over a short arc
SEG_MIN = 12
LINE_RMS = 0.025
MERGE_DEG = 8.0
MERGE_D = 0.05
KEEP_BEAMS = 30
MAX_INNOV_M = 0.40
MAX_INNOV_DEG = 15.0


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WallFix(Node):
    def __init__(self, mode, robot=None, frames=24, field=(3.02, 2.00), use_blueprint=False):
        super().__init__('wall_fix')
        self.mode = mode
        self.robot = robot or (0.0, 0.0, 0.0)
        self.want = frames
        self.scans = []
        self.walls = []
        self.pending = False
        self.last_scan = None
        self.last_fix = None
        self.misses = 0
        self.hits = 0
        self.off = [0.0, 0.0, 0.0]
        self.field = field
        self.use_blueprint = use_blueprint
        self.anchored = robot is None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.br = tf2_ros.TransformBroadcaster(self)
        self.create_timer(0.033, self.tick)

    # ---------------------------------------------------------------- plumbing
    def odom_pose(self):
        try:
            t = self.buf.lookup_transform('odom', 'base_link', Time(), Duration(seconds=0.2))
        except Exception:
            return None
        tr, q = t.transform.translation, t.transform.rotation
        return tr.x, tr.y, yaw_of(q), t.header.stamp

    def on_scan(self, msg):
        self.last_scan = msg
        if self.mode == 'learn' and len(self.scans) < self.want:
            self.scans.append(msg)
            if len(self.scans) >= self.want:
                self.pending = True

    # ---------------------------------------------------------------- geometry
    @staticmethod
    def beams(msg):
        out = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < MIN_R or r > MAX_R:
                continue
            a = msg.angle_min + i * msg.angle_increment
            out.append((a, r * math.cos(a), r * math.sin(a), r))
        return out

    def segments(self, msg):
        """Split one scan into short, roughly straight runs of beams."""
        beams = self.beams(msg)
        segs, cur, prev = [], [], None
        for a, x, y, r in beams:
            if prev is not None:
                da = a - prev[0]
                if da > math.radians(SEG_DEG) or abs(r - prev[1]) > SEG_JUMP or len(cur) >= SEG_MAX:
                    segs.append(cur)
                    cur = []
            cur.append((a, x, y, r))
            prev = (a, r)
        if cur:
            segs.append(cur)
        return [s for s in segs if len(s) >= SEG_MIN]

    @staticmethod
    def fit(points):
        xy = np.array(points, dtype=float)
        mean = xy.mean(axis=0)
        _, _, vt = np.linalg.svd(xy - mean)
        d = vt[0]
        n = np.array([-d[1], d[0]])
        if n @ mean < 0.0:
            n = -n
        d_off = float(n @ mean)
        resid = xy @ n - d_off
        return n, d_off, float(np.sqrt((resid ** 2).mean()))

    # ------------------------------------------------------------------- learn
    def learn(self):
        mx, my, mth = self.robot
        c, s = math.cos(mth), math.sin(mth)
        cand = []
        for msg in self.scans:
            for seg in self.segments(msg):
                pts = [(c * x - s * y + mx, s * x + c * y + my) for _, x, y, _ in seg]
                n, d, rms = self.fit(pts)
                if rms <= LINE_RMS:
                    cand.append([n, d, rms, len(pts)])

        merged = []
        for n, d, rms, k in cand:
            for m in merged:
                ang = abs(wrap(math.atan2(n[1], n[0]) - math.atan2(m[0][1], m[0][0])))
                if ang > math.radians(MERGE_DEG) or abs(d - m[1]) > MERGE_D:
                    continue
                total = m[3] + k
                m[1] = (m[1] * m[3] + d * k) / total
                m[2] = (m[2] * m[3] + rms * k) / total
                m[3] = total
                break
            else:
                merged.append([n, d, rms, k])

        merged = [m for m in merged if m[3] >= KEEP_BEAMS and m[2] <= LINE_RMS]
        merged.sort(key=lambda m: -m[3])
        self.walls = [{'n': [float(m[0][0]), float(m[0][1])], 'd': float(m[1]),
                       'rms': float(m[2]), 'n_beams': int(m[3])} for m in merged[:10]]

        odom = self.odom_pose()
        ox, oy, oth = (odom[0], odom[1], odom[2]) if odom else (0.0, 0.0, 0.0)
        parent = os.path.dirname(WALLS)
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        with open(WALLS, 'w') as fh:
            json.dump({'robot': [mx, my, mth], 'odom': [ox, oy, oth], 'walls': self.walls}, fh, indent=1)
        self.get_logger().info('learn: %d segments, kept %d walls' % (len(cand), len(self.walls)))
        for W in self.walls:
            nx, ny = W['n']
            pred = W['d'] - (nx * mx + ny * my)
            self.get_logger().info('wall: normal %+6.1f deg, d %6.3f m, %.2f m in front, %d beams, rms %.3f'
                                   % (math.degrees(math.atan2(ny, nx)), W['d'], pred, W['n_beams'], W['rms']))
        self.get_logger().info('learn: wrote %s' % WALLS)

    # --------------------------------------------------------------------- run
    def blueprint(self):
        """The four walls of the field, straight from the task sheet."""
        W, H = self.field
        return [
            {'n': [1.0, 0.0], 'd': 0.0, 'n_beams': 0, 'rms': 0.0},     # west wall   x = 0
            {'n': [-1.0, 0.0], 'd': -W, 'n_beams': 0, 'rms': 0.0},     # east wall   x = W
            {'n': [0.0, 1.0], 'd': 0.0, 'n_beams': 0, 'rms': 0.0},     # south wall  y = 0
            {'n': [0.0, -1.0], 'd': -H, 'n_beams': 0, 'rms': 0.0},     # north wall  y = H
        ]

    def load(self):
        with open(WALLS) as fh:
            data = json.load(fh)
        self.walls = data['walls']
        mx, my, mth = data['robot']
        ox, oy, oth = data['odom']
        c, s = math.cos(mth - oth), math.sin(mth - oth)
        # map = R(mth - oth) * odom + t, with t chosen so the robot maps onto itself
        self.off = [mx - (c * ox - s * oy), my - (s * ox + c * oy), wrap(mth - oth)]
        self.get_logger().info('wall_fix: %d walls loaded, map->odom offset %.3f %.3f %.1f deg'
                               % (len(self.walls), self.off[0], self.off[1], math.degrees(self.off[2])))

    def match(self, msg, pose):
        """One Gauss-Newton step towards whatever pose puts the walls back on their lines."""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        base = self.beams(msg)
        if not base:
            return None
        rows, rhs, used = [], [], 0
        normals = []
        for W in self.walls:
            nx, ny = W['n']
            pred = W['d'] - (nx * x + ny * y)
            if pred <= 0.05:
                continue
            picked = []
            for a, bx, by, r in base:
                wx = c * bx - s * by + x
                wy = s * bx + c * by + y
                e = nx * wx + ny * wy - W['d']
                if abs(e) > 0.45 or r < pred - 0.35:
                    continue
                # de/dtheta for a point that turns with the body
                de = nx * (-s * bx - c * by) + ny * (c * bx - s * by)
                picked.append((e, de))
            if len(picked) < 6:
                continue
            normals.append(math.atan2(ny, nx))
            picked.sort()
            step = max(1, len(picked) // 24)
            for e, de in picked[::step]:
                rows.append([nx, ny, de])
                rhs.append(-e)
            used += 1
        if used < 1 or len(rows) < 8:
            return None
        spread = 0.0
        for i in range(len(normals)):
            for j in range(i + 1, len(normals)):
                spread = max(spread, abs(wrap(normals[i] - normals[j])))
        if spread < math.radians(25.0):
            # one surface can only pin the distance to it; leave the heading alone
            for row in rows:
                row[2] = 0.0
        A = np.array(rows, dtype=float)
        b = np.array(rhs, dtype=float)
        lam = np.diag([0.05, 0.05, 0.30])
        try:
            sol = np.linalg.solve(A.T @ A + lam, A.T @ b)
        except Exception:
            return None
        return float(sol[0]), float(sol[1]), float(sol[2])

    def tick(self):
        if self.pending:
            if self.odom_pose() is None:
                return
            self.pending = False
            self.learn()
            if self.mode == 'learn':
                self.destroy_node()
                rclpy.shutdown()
            return
        if self.mode != 'run' or not self.walls:
            return
        odom = self.odom_pose()
        if odom is None:
            return
        ox, oy, oth, stamp = odom
        if not self.anchored:
            # the caller told us where the robot really is; put map->odom there
            mx, my, mth = self.robot
            self.off[2] = wrap(mth - oth)
            c, s = math.cos(self.off[2]), math.sin(self.off[2])
            self.off[0] = mx - (c * ox - s * oy)
            self.off[1] = my - (s * ox + c * oy)
            self.anchored = True
            self.get_logger().info('wall_fix: anchored at (%.2f, %.2f, %.0f deg), map->odom %.3f %.3f %.1f deg'
                                   % (mx, my, math.degrees(mth), self.off[0], self.off[1],
                                      math.degrees(self.off[2])))
        c, s = math.cos(self.off[2]), math.sin(self.off[2])
        px = c * ox - s * oy + self.off[0]
        py = s * ox + c * oy + self.off[1]
        pth = wrap(oth + self.off[2])

        msg = self.last_scan
        if msg is not None:
            out = self.match(msg, (px, py, pth))
            if out is None:
                self.misses += 1
                if self.misses % 40 == 1:
                    self.get_logger().info('wall fix: no usable pair of walls at (%.2f, %.2f, %.0f deg)'
                                           % (px, py, math.degrees(pth)))
            else:
                dx, dy, dth = out
                if math.hypot(dx, dy) < MAX_INNOV_M and abs(dth) < math.radians(MAX_INNOV_DEG):
                    self.hits += 1
                    # turning the odom frame also swings the robot's map position, so
                    # fold that back out of the translation to keep the pose we solved for
                    sc, ss = math.cos(self.off[2]), math.sin(self.off[2])
                    swing_x = (-ss * ox - sc * oy) * dth
                    swing_y = (sc * ox - ss * oy) * dth
                    self.off[0] += 0.30 * (dx - swing_x)
                    self.off[1] += 0.30 * (dy - swing_y)
                    self.off[2] = wrap(self.off[2] + 0.30 * dth)
                    self.last_fix = (dx, dy, dth)
                    if self.hits % 20 == 1:
                        self.get_logger().info('wall fix: %+.3f %+.3f m, %+.1f deg (hits %d)'
                                               % (dx, dy, math.degrees(dth), self.hits))

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = self.off[0]
        t.transform.translation.y = self.off[1]
        t.transform.rotation.z = math.sin(self.off[2] / 2.0)
        t.transform.rotation.w = math.cos(self.off[2] / 2.0)
        self.br.sendTransform(t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['learn', 'run'])
    ap.add_argument('--robot', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--frames', type=int, default=24)
    ap.add_argument('--blueprint', action='store_true',
                    help='match the four walls of the field instead of learned lines')
    ap.add_argument('--field', nargs=2, type=float, default=(3.02, 2.00), metavar=('W', 'H'))
    ap.add_argument('--off-yaw-deg', type=float, default=180.0,
                    help='map->odom yaw to start from in blueprint mode')
    args = ap.parse_args()
    robot = None
    if args.robot:
        robot = (args.robot[0], args.robot[1], math.radians(args.robot[2]))
    rclpy.init()
    node = WallFix(args.mode, robot=robot, frames=args.frames,
                  field=(args.field[0], args.field[1]), use_blueprint=args.blueprint)
    if args.mode == 'run':
        if args.blueprint:
            node.walls = node.blueprint()
            node.off = [0.0, 0.0, math.radians(args.off_yaw_deg)]
            node.get_logger().info('wall_fix: blueprint %.2f x %.2f m, map->odom %.3f %.3f %.1f deg'
                                   % (node.field[0], node.field[1], node.off[0], node.off[1],
                                      math.degrees(node.off[2])))
        else:
            try:
                node.load()
            except Exception as exc:
                node.get_logger().error('run: cannot read %s (%s)' % (WALLS, exc))
                return 2
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if 'ExternalShutdown' not in type(exc).__name__:
            raise
    return 0


if __name__ == '__main__':
    sys.exit(main())
