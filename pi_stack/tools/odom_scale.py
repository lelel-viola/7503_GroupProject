#!/usr/bin/env python3
"""Measure the odometry scale against the lidar, which does not use odometry.

The car is pointed at a wall.  Each burst moves it a short way; between bursts
two lidar profiles of the same static wall are compared, and the translation
that best explains the change is fitted in closed form:

    dr(theta) = -(tx*cos(theta) + ty*sin(theta))

That translation is the truth (the wall does not move), and its length is
rotation invariant, so it does not matter that the lidar is mounted at some
unknown angle.  The odometry displacement over the same burst is then just the
difference of two /odom_raw poses.  scale = odom / lidar.
"""
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BINS = 720
MIN_R = 0.28          # below this it is the mast, not the world
MAX_R = 4.00
BURSTS = 8
STEADY = 0.03         # a bin that moves more than 3 cm between frames is noise
SPEED = 0.12
BURST_S = 1.20
FRAME_ANGLE = math.radians(109.0)   # where body +x shows up in the lidar frame


class Probe(Node):
    def __init__(self):
        super().__init__('odom_scale')
        self.frames = []
        self.pose = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_raw', self.cb_odom, 10)

    def cb_scan(self, msg):
        self.frames.append(msg)
        if len(self.frames) > 40:
            self.frames.pop(0)

    def cb_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    # -- profile ----------------------------------------------------------
    def profile(self, n=5, settle=0.0):
        """Median of n frames on a fixed grid; also return a per-bin spread.

        The driver changes the beam count from frame to frame, so every frame
        is resampled onto the same 720-bin grid first.
        """
        if settle:
            time.sleep(settle)
        self.frames.clear()
        t0 = time.time()
        while len(self.frames) < n and time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.frames:
            return None, None, None

        grid = []
        for f in self.frames:
            cols = [float('inf')] * BINS
            inc = 2.0 * math.pi / BINS
            for i, r in enumerate(f.ranges):
                if not math.isfinite(r) or r <= f.range_min or r >= f.range_max:
                    continue
                a = f.angle_min + i * f.angle_increment
                b = int((a + math.pi) / inc) % BINS
                if r < cols[b]:
                    cols[b] = r
            grid.append(cols)

        inc = 2.0 * math.pi / BINS
        ang = [-math.pi + i * inc for i in range(BINS)]
        med, spread = [], []
        k = len(grid)
        for i in range(BINS):
            v = sorted(g[i] for g in grid)
            med.append(v[k // 2])
            spread.append(v[-1] - v[0] if math.isfinite(v[-1]) else float('inf'))
        return ang, med, spread

    def front_range(self, ang, rng):
        near = [r for a, r in zip(ang, rng)
                if abs(((a - FRAME_ANGLE + math.pi) % (2 * math.pi)) - math.pi) < 0.25
                and math.isfinite(r) and MIN_R <= r <= MAX_R]
        return min(near) if near else None

    def burst(self, vx, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            t = Twist()
            t.linear.x = vx
            self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.05)
        for _ in range(6):
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.05)


def _solve(a, r1, r2, keep):
    sxx = sxy = syy = bx = by = 0.0
    n = 0
    for i, (ang, x, y) in enumerate(zip(a, r1, r2)):
        if keep is not None and not keep[i]:
            continue
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if x < MIN_R or y < MIN_R or x > MAX_R or y > MAX_R:
            continue
        dr = y - x
        c, sn = math.cos(ang), math.sin(ang)
        sxx += c * c
        sxy += c * sn
        syy += sn * sn
        bx += -dr * c
        by += -dr * sn
        n += 1
    det = sxx * syy - sxy * sxy
    if n < 25 or abs(det) < 1e-9:
        return None, None, n
    tx = (bx * syy - by * sxy) / det
    ty = (by * sxx - bx * sxy) / det
    return tx, ty, n


def fit_translation(a1, r1, a2, r2, s1=None, s2=None):
    """Least squares (tx, ty) with dr = -(tx cos + ty sin), outliers trimmed.

    A single pass is easily pulled around by the few bins that flicker between
    a real return and infinity, so the fit is run again after dropping the bins
    whose residual is more than three sigma out.
    """
    tx, ty, n = _solve(a1, r1, r2, None)
    if tx is None:
        return None, None, n
    res = []
    for ang, x, y in zip(a1, r1, r2):
        if not (math.isfinite(x) and math.isfinite(y)):
            res.append(None)
            continue
        if x < MIN_R or y < MIN_R or x > MAX_R or y > MAX_R:
            res.append(None)
            continue
        res.append((y - x) + (tx * math.cos(ang) + ty * math.sin(ang)))
    good = [abs(v) for v in res if v is not None]
    if len(good) < 25:
        return tx, ty, n
    good.sort()
    sigma = good[int(0.7 * len(good))] or 1e-3
    keep = [v is not None and abs(v) <= 3.0 * sigma for v in res]
    tx2, ty2, n2 = _solve(a1, r1, r2, keep)
    if tx2 is None:
        return tx, ty, n
    return tx2, ty2, n2


def main():
    rclpy.init()
    node = Probe()
    t0 = time.time()
    while node.pose is None and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.pose is None:
        print('no /odom_raw -- is serial_base running?')
        return 1

    ang, rng, spr = node.profile(8)
    if ang is None:
        print('no /scan')
        return 1
    for deg in (0, 45, 90, 109, 135, 180, -90):
        w = [r for a, r in zip(ang, rng)
             if abs(((a - math.radians(deg) + math.pi) % (2 * math.pi)) - math.pi) < 0.10
             and math.isfinite(r) and MIN_R <= r <= MAX_R]
        print('  bearing %+4d deg : %s' % (deg, '%.2f m' % min(w) if w else '-'))
    ang2, rng2, _ = node.profile(8, settle=2.0)
    moved = [abs(a - b) for a, b in zip(rng, rng2)
             if math.isfinite(a) and math.isfinite(b) and a > MIN_R and b > MIN_R]
    if moved:
        moved.sort()
        jitter = moved[len(moved) // 2]
        print('scene stillness: median |dr| over 2 s = %.0f mm %s'
              % (jitter * 1000.0,
                 '(ok)' if jitter < 0.02 else '(-- SOMETHING IS MOVING IN VIEW --)'))
    ang, rng = ang2, rng2

    front = node.front_range(ang, rng)
    print('front wall at %s m (lidar bearing %.0f deg)'
          % ('%.2f' % front if front else 'unknown', math.degrees(FRAME_ANGLE)))
    if front is None:
        print('cannot see the wall ahead -- point the nose at it and retry')
        return 1
    travel = BURSTS * SPEED * BURST_S
    direction = 1.0 if front > travel + 0.45 else -1.0
    print('driving %s, %d bursts of %.2f m at %.2f m/s'
          % ('toward the wall' if direction > 0 else 'away from the wall',
             BURSTS, SPEED * BURST_S, SPEED))

    first_ang, first_rng = ang, rng
    first_pose = node.pose
    odom_total = 0.0
    lidar_total = 0.0
    rows = []
    runs = []
    prev_ang, prev_rng, prev_spr = ang, rng, spr
    prev_pose = node.pose
    for i in range(BURSTS):
        node.burst(SPEED * direction, BURST_S)
        time.sleep(0.6)
        cur_ang, cur_rng, cur_spr = node.profile(5, settle=0.4)
        if cur_ang is None:
            print('lost the scan at burst %d' % i)
            break
        tx, ty, n = fit_translation(prev_ang, prev_rng, cur_ang, cur_rng, prev_spr, cur_spr)
        if tx is None:
            print('burst %d: fit failed (%d common beams)' % (i, n))
            continue
        cur_pose = node.pose
        dx = cur_pose[0] - prev_pose[0]
        dy = cur_pose[1] - prev_pose[1]
        d_odom = math.hypot(dx, dy)
        d_lidar = math.hypot(tx, ty)
        odom_total += d_odom
        lidar_total += d_lidar
        rows.append((d_odom, d_lidar, n))
        print('  burst %d  odom %.3f m   lidar %.3f m @ %+6.1f deg   %3d beams   ratio %s'
              % (i + 1, d_odom, d_lidar, math.degrees(math.atan2(ty, tx)), n,
                 '%.3f' % (d_odom / d_lidar) if d_lidar > 0.005 else '-'))
        prev_ang, prev_rng, prev_spr, prev_pose = cur_ang, cur_rng, cur_spr, cur_pose

    print()
    for _ in range(3):
        rclpy.spin_once(node, timeout_sec=0.1)
    last_pose = node.pose
    if True:
        a3, r3, _ = node.profile(8, settle=0.5)
        print('  bearing table after the run:')
        for deg in (0, 45, 90, 109, 135, 180, -90):
            w = [r for a, r in zip(a3, r3)
                 if abs(((a - math.radians(deg) + math.pi) % (2 * math.pi)) - math.pi) < 0.10
                 and math.isfinite(r) and MIN_R <= r <= MAX_R]
            print('    %+4d deg : %s' % (deg, '%.2f m' % min(w) if w else '-'))
        f0 = node.front_range(ang, rng)
        f1 = node.front_range(a3, r3)
        if f0 and f1:
            print('  wall ahead: %.2f m -> %.2f m, changed %.3f m'
                  % (f0, f1, abs(f1 - f0)))
            print('  the car drove %.3f m by odometry'
                  % math.hypot(last_pose[0] - first_pose[0], last_pose[1] - first_pose[1]))
    last_ang, last_rng, _ = node.profile(6, settle=0.3)
    last_pose = node.pose
    if last_ang is not None:
        tx, ty, n = fit_translation(first_ang, first_rng, last_ang, last_rng)
        if tx is not None:
            d_lidar = math.hypot(tx, ty)
            d_odom = math.hypot(last_pose[0] - first_pose[0],
                                last_pose[1] - first_pose[1])
            scale = d_odom / d_lidar if d_lidar > 0.01 else float('nan')
            print('WHOLE RUN over %d beams: odom %.3f m   lidar %.3f m   scale %.4f'
                  % (n, d_odom, d_lidar, scale))
            runs.append(scale)
    if runs:
        runs.sort()
        print('median whole-run scale over %d trials: %.4f' % (len(runs), runs[len(runs) // 2]))
    if lidar_total > 0.05:
        print('odom total %.3f m, lidar total %.3f m, scale odom/lidar = %.4f'
              % (odom_total, lidar_total, odom_total / lidar_total))
        print('heading drift over the run: %+.1f deg'
              % math.degrees(node.pose[2] - prev_pose[2]))
        if rows:
            med = statistics.median([o / l for o, l, _ in rows if l > 0.01])
            print('median per-burst ratio %.4f' % med)
    else:
        print('the car did not move far enough to measure anything')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
