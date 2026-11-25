#!/usr/bin/env python3
"""Coverage tour that actually looks where it is going.

The first version tripped on the robot's own frame (a ring of fixed returns at
0.05-0.30 m) so the guard had to be switched off, and then the tour drove into
chairs.  This one separates the two problems:

  * the frame is learned once, while standing still, as the set of bearings
    whose range is short *and* unchanging -- those are ignored;
  * before every leg the corridor in the direction of travel is measured
    against what the leg needs, and the leg is refused if it does not fit;
  * during a leg the corridor is re-checked every 0.15 m.

Bearings are in the lidar frame, which is bolted about 109 deg off the chassis,
so "straight ahead" is lidar +109 deg; that is measured, see FRAME_ANGLE.

    python3 tools/auto_tour2.py --dry          # just report the clearances
    python3 tools/auto_tour2.py                # drive if it is safe
"""

import argparse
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
MIN_R = 0.12
MAX_R = 6.0
FRAME_ANGLE = math.radians(109.0)   # lidar bearing that points out the nose
SIDE_A = 1.20
SIDE_B = 0.70
LAPS = 2
SPIN = 0.40
FWD = 0.06
CLEAR_MARGIN = 0.22                 # how much more than the leg we want free
STOP_M = 0.30                       # refuse to drive closer than this


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class Tour(Node):
    def __init__(self):
        super().__init__('auto_tour2')
        self.create_subscription(LaserScan, '/scan_fixed', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_raw', self._on_odom, 20)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 20)
        self.prof = None
        self.pose = None
        self.self_mask = [False] * BINS

    # ---- inputs ---------------------------------------------------------
    def _on_scan(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return
        grid = [float('inf')] * BINS
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= 0.0 or r < MIN_R or r > MAX_R:
                continue
            a = msg.angle_min + i * msg.angle_increment
            b = int((a + math.pi) / (2.0 * math.pi) * BINS) % BINS
            if r < grid[b]:
                grid[b] = r
        self.prof = grid

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw)

    # ---- helpers --------------------------------------------------------
    def spin_once(self, n=1, timeout=0.15):
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=timeout)

    def wait_scan(self, timeout=10.0):
        t0 = time.time()
        while self.prof is None and time.time() - t0 < timeout:
            self.spin_once()
        return self.prof is not None

    def wait_pose(self, timeout=10.0):
        t0 = time.time()
        while self.pose is None and time.time() - t0 < timeout:
            self.spin_once()
        return self.pose is not None

    def collect(self, frames=6, settle=0.0):
        """Median range per bin over a few frames."""
        time.sleep(settle)
        acc = [[] for _ in range(BINS)]
        for _ in range(frames):
            self.spin_once(3, 0.05)
            if self.prof is None:
                continue
            for i, r in enumerate(self.prof):
                if math.isfinite(r):
                    acc[i].append(r)
        return [statistics.median(v) if v else float('inf') for v in acc]

    def learn_self(self, frames=15):
        """Fixed short returns are the frame, not obstacles."""
        seen = []
        for _ in range(frames):
            self.spin_once(2, 0.05)
            if self.prof is not None:
                seen.append(self.prof)
        mask = [False] * BINS
        for i in range(BINS):
            vals = [p[i] for p in seen if math.isfinite(p[i])]
            if len(vals) >= frames * 0.7:
                vals.sort()
                if vals[len(vals) // 2] < 0.30 and (vals[-1] - vals[0]) < 0.06:
                    mask[i] = True
                    mask[(i - 1) % BINS] = True
                    mask[(i + 1) % BINS] = True
        return mask

    def corridor(self, prof, bearing, half_deg=14.0):
        """Nearest unmasked return inside a cone, and where it is."""
        lo = bearing - math.radians(half_deg)
        hi = bearing + math.radians(half_deg)
        best = float('inf')
        where = None
        for k in range(-BINS // 2, BINS // 2):
            a = k * 2.0 * math.pi / BINS
            if not (lo <= a <= hi):
                continue
            i = k % BINS
            if self.self_mask[i]:
                continue
            r = prof[i]
            if r < best:
                best = r
                where = a
        return best, where

    # ---- motion ---------------------------------------------------------
    def send(self, vx, wz=0.0):
        m = Twist()
        m.linear.x = float(vx)
        m.angular.z = float(wz)
        self.pub.publish(m)

    def halt(self, n=25):
        for _ in range(n):
            self.send(0.0, 0.0)
            self.spin_once(1, 0.02)
            time.sleep(0.01)

    def turn_to(self, target):
        t0 = time.time()
        while time.time() - t0 < 20.0:
            self.spin_once(2)
            err = wrap(target - self.pose[2])
            if abs(err) < math.radians(3.0):
                break
            self.send(0.0, max(-SPIN, min(SPIN, 1.6 * err)))
            time.sleep(0.02)
        self.halt(15)

    def leg(self, dist, label):
        """Drive `dist` metres along the nose, checking the corridor."""
        sign = 1.0 if dist >= 0 else -1.0
        if not self.check_corridor(abs(dist) + CLEAR_MARGIN, label, sign):
            return False
        start = self.pose
        syaw = start[2]
        t0 = time.time()
        last = 0.0
        while time.time() - t0 < abs(dist) / FWD * 2.5 + 4.0:
            self.spin_once(2)
            dx = self.pose[0] - start[0]
            dy = self.pose[1] - start[1]
            along = (dx * math.cos(syaw) + dy * math.sin(syaw)) * sign
            if along >= abs(dist) - 0.012:
                break
            if along - last > 0.15:
                last = along
                if not self.check_corridor(0.45, label, sign, quiet=True):
                    self.halt(25)
                    return False
            err = wrap(syaw - self.pose[2])
            self.send(FWD * sign, max(-0.5, min(0.5, 1.2 * err)))
            time.sleep(0.02)
        self.halt(15)
        return True

    def check_corridor(self, need, label, sign=1.0, quiet=False):
        prof = self.collect(frames=5)
        bearing = FRAME_ANGLE + (math.pi if sign < 0 else 0.0)
        near, where = self.corridor(prof, bearing)
        ok = near >= max(STOP_M, need)
        if not quiet:
            print('  corridor %-12s need %.2f m, clear %.2f m%s  %s'
                  % (label, need, near,
                     ' @ %+5.1f deg' % math.degrees(where) if where is not None else '',
                     'ok' if ok else 'BLOCKED'))
        return ok


    def spin_full(self, turns=1.0):
        """Turn on the spot so the whole surroundings get mapped."""
        accum = 0.0
        prev = self.pose[2]
        t0 = time.time()
        while accum < turns * 2.0 * math.pi - 0.06 and time.time() - t0 < 60.0:
            self.spin_once(2)
            now = self.pose[2]
            accum += wrap(now - prev)
            prev = now
            self.send(0.0, SPIN)
            time.sleep(0.02)
        self.halt(20)

    def step(self, dist, label):
        """One short move, refused unless the corridor has the room."""
        if not self.check_corridor(0.45, label, 1.0 if dist >= 0 else -1.0, quiet=True):
            return 0.0
        start = self.pose
        syaw = start[2]
        sign = 1.0 if dist >= 0 else -1.0
        t0 = time.time()
        while time.time() - t0 < abs(dist) / FWD * 2.5 + 3.0:
            self.spin_once(2)
            dx = self.pose[0] - start[0]
            dy = self.pose[1] - start[1]
            along = (dx * math.cos(syaw) + dy * math.sin(syaw)) * sign
            if along >= abs(dist) - 0.012:
                break
            err = wrap(syaw - self.pose[2])
            self.send(FWD * sign, max(-0.5, min(0.5, 1.2 * err)))
            time.sleep(0.02)
        self.halt(15)
        dx = self.pose[0] - start[0]
        dy = self.pose[1] - start[1]
        return (dx * math.cos(syaw) + dy * math.sin(syaw)) * sign

    def patrol(self, cycles=3, reach=1.60, step=0.20):
        """Drive down the open aisle and back, mapping as it goes.

        A fixed rectangle assumes a clear floor, which this venue does not
        have.  Instead the robot walks the corridor it can actually see: each
        20 cm step is refused if the next half metre is not clear, and it turns
        a full circle at each end so the map gets the sides too.
        """
        for c in range(cycles):
            went = 0.0
            while went < reach - 1e-3:
                got = self.step(step, 'fwd %d.%02d' % (c, went))
                if got < step * 0.5:
                    print('  cycle %d: blocked after %.2f m' % (c + 1, went))
                    break
                went += got
            print('  cycle %d: forward %.2f m -> x %+.3f y %+.3f'
                  % (c + 1, went, self.pose[0], self.pose[1]))
            self.spin_full()
            back = 0.0
            while back < went - 1e-3:
                got = self.step(-min(step, went - back), 'back %d.%02d' % (c, back))
                if got < step * 0.3:
                    print('  cycle %d: blocked on the way back at %.2f m' % (c + 1, back))
                    break
                back += got
            print('  cycle %d: back %.2f m' % (c + 1, back))
            self.spin_full()


    def best_dir(self, step_deg=15.0):
        """Pick the most open direction to hop toward (scan frame bearing)."""
        prof = self.collect(frames=5)
        best = (None, -1.0)
        for k in range(int(round(360.0 / step_deg))):
            b = FRAME_ANGLE + math.radians(k * step_deg)
            near, _ = self.corridor(prof, b)
            if near > best[1]:
                best = (b, near)
        return best

    def explore(self, cycles=6, hop=0.45):
        """Greedy exploration: look all round, hop into the widest gap.

        Every hop is refused unless the corridor ahead is clear, so the robot
        never commits to a direction it cannot see the end of.  After each hop
        it spins a full circle, which is what actually fills the map.
        """
        for c in range(cycles):
            self.spin_full()
            bearing, clear = self.best_dir()
            goal = wrap(self.pose[2] + wrap(bearing - FRAME_ANGLE))
            self.turn_to(goal)
            gone = min(hop, max(0.0, clear - 0.36))
            got = 0.0
            while gone - got > 0.10:
                piece = min(0.20, gone - got)
                g = self.step(piece, 'hop %d.%02d' % (c + 1, got))
                if g < piece * 0.5:
                    print('  explore %d: blocked at %.2f m of %.2f m'
                          % (c + 1, got, gone))
                    break
                got += g
            print('  explore %d: %4.0f deg clear %.2f m -> moved %.2f m  x %+.3f y %+.3f'
                  % (c + 1, math.degrees(wrap(bearing - FRAME_ANGLE)), clear, got,
                     self.pose[0], self.pose[1]))
            if got < 0.05:
                print('  explore: nowhere open, stopping')
                break


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry', action='store_true', help='only report clearances')
    ap.add_argument('--explore', type=int, default=0,
                    help='greedy exploration for N hops, then stop')
    ap.add_argument('--laps', type=int, default=LAPS)
    ap.add_argument('--patrol', action='store_true',
                    help='walk the open aisle instead of a fixed rectangle')
    args = ap.parse_args()

    rclpy.init()
    node = Tour()
    if not node.wait_scan() or not node.wait_pose():
        print('no /scan_fixed or no /odom_raw')
        return 1

    node.self_mask = node.learn_self()
    print('self returns masked on %d of %d bearings' % (sum(node.self_mask), BINS))

    prof = node.collect(frames=6)
    print('clearance around the robot:')
    for deg in (109, 19, -71, -161, 0, 90, 180, -90):
        near, where = node.corridor(prof, math.radians(deg), half_deg=20.0)
        print('   nose%+4d deg : %5.2f m' % (deg - 109, near))

    if args.dry:
        node.destroy_node()
        rclpy.try_shutdown()
        return 0

    print('start  x %+.3f  y %+.3f  yaw %+.1f deg'
          % (node.pose[0], node.pose[1], math.degrees(node.pose[2])))
    if args.patrol:
        t_all = time.time()
        node.patrol()
        node.halt(30)
        print('end    x %+.3f  y %+.3f  yaw %+.1f deg  (%.0f s)'
              % (node.pose[0], node.pose[1], math.degrees(node.pose[2]),
                 time.time() - t_all))
        node.destroy_node()
        rclpy.try_shutdown()
        return 0
    if args.explore:
        t_all = time.time()
        node.explore(args.explore)
        node.halt(30)
        print('end    x %+.3f  y %+.3f  yaw %+.1f deg  (%.0f s)'
              % (node.pose[0], node.pose[1], math.degrees(node.pose[2]),
                 time.time() - t_all))
        node.destroy_node()
        rclpy.try_shutdown()
        return 0
    plan = [(-0.35, 0.0)]
    for _ in range(args.laps):
        plan += [(SIDE_A, 90.0), (SIDE_B, 90.0), (SIDE_A, 90.0), (SIDE_B, 90.0)]

    t_all = time.time()
    for k, (dist, turn) in enumerate(plan, 1):
        if turn:
            node.turn_to(wrap(node.pose[2] + math.radians(turn)))
        label = '%d/%d %.2fm' % (k, len(plan), dist)
        if not node.leg(dist, label):
            print('  %s REFUSED -- stopping the tour here' % label)
            break
        print('  %-14s -> x %+.3f y %+.3f yaw %+.1f deg'
              % (label, node.pose[0], node.pose[1], math.degrees(node.pose[2])))
    node.halt(30)
    print('end    x %+.3f  y %+.3f  yaw %+.1f deg  (%.0f s)'
          % (node.pose[0], node.pose[1], math.degrees(node.pose[2]), time.time() - t_all))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
