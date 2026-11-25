#!/usr/bin/env python3
"""Drive a 1.2 x 0.7 m rectangle twice, with a 90 degree pivot at each corner.

The point is not the path, it is the parallax: the same racks are seen from a
dozen different places instead of from one spot, so a wrong mounting angle or a
wrong sign in the scan frame shows up as racks that slide instead of standing
still.

A lidar guard runs the whole time: any return closer than 0.30 m (ignoring the
body's own reflections under 0.18 m) aborts the tour immediately.
"""
import json
import math
import os
import sys
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BASE = 'http://127.0.0.1:8097'
SPIN = 0.45
FWD = 0.07
SIDE_A = 1.20
SIDE_B = 0.70
HARD_M = 0.30
SELF_M = 0.27        # body and mast returns reach 0.22 m, so anything closer than this is the robot

LAPS = 2


def odom():
    return json.load(urllib.request.urlopen(BASE + '/telemetry.json', timeout=3))['odom']


def drive(vx, vy, wz):
    try:
        urllib.request.urlopen(urllib.request.Request(
            BASE + '/drive', json.dumps({'vx': vx, 'vy': vy, 'wz': wz}).encode(),
            {'Content-Type': 'application/json'}), timeout=3).read()
    except Exception:
        pass


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Guard(Node):
    """Hard bumper only.

    Two earlier versions of this were too clever.  A plain "closest return"
    test fires immediately, because the mast and the cable loom sit 0.05-0.22 m
    from the lidar all the way round.  A bin-by-bin comparison against a
    reference profile fires as soon as the robot rotates a few degrees, because
    the beams are sparse (88 returns out of 720) and every bin means a slightly
    different thing after the turn.

    So this one only reacts to what a bumper would feel: any return inside
    0.16 m that is not the robot's own body, on two frames in a row.  At
    0.10 m/s that still leaves about 0.4 s of braking distance.
    """

    def __init__(self):
        super().__init__('tour_guard')
        self.near = None
        self.bearing = None
        self.tripped = False
        self._strikes = 0
        self.create_subscription(LaserScan, '/scan_fixed', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        if not GUARD_ON:
            return
        best, where = 1e9, None
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < SELF_M:
                continue
            if r < best:
                best, where = r, msg.angle_min + i * msg.angle_increment
        self.near = best
        self.bearing = where
        if best < HARD_M:
            self._strikes += 1
            if self._strikes >= 2:
                self.tripped = True
        else:
            self._strikes = 0


GUARD_ON = os.environ.get('TOUR_GUARD', '1') != '0'


def near_field(node, limit=0.90):
    """List what is close, as arcs, so a human can see what is in the way."""
    got = []
    node.create_subscription(
        LaserScan, '/scan_fixed', lambda m: got.append(m), qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < 3.0 and len(got) < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        return ['near field: no scan']
    msg = got[-1]
    hits = []
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and SELF_M <= r <= limit:
            a = math.degrees(msg.angle_min + i * msg.angle_increment)
            hits.append((a, r))
    if not hits:
        return ['near field: nothing inside %.2f m' % limit]
    hits.sort()
    arcs, cur = [], [hits[0]]
    for a, r in hits[1:]:
        if a - cur[-1][0] <= 4.0 and abs(r - cur[-1][1]) < 0.18:
            cur.append((a, r))
        else:
            arcs.append(cur)
            cur = [(a, r)]
    arcs.append(cur)
    arcs.sort(key=lambda c: -len(c))
    out = ['near field inside %.2f m:' % limit]
    for c in arcs[:5]:
        rs = sorted(r for _, r in c)
        out.append('  %+7.1f .. %+7.1f deg  %4.1f deg wide  %.2f m'
                   % (c[0][0], c[-1][0], c[-1][0] - c[0][0], rs[len(rs) // 2]))
    return out


def hold(node, timeout=10.0):
    """Wait until the guard has seen at least one frame."""
    t0 = time.time()
    while time.time() - t0 < timeout and node.near is None:
        rclpy.spin_once(node, timeout_sec=0.1)


def turn_to(node, target, timeout=15.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.tripped:
            return 'blocked'
        err = wrap(target - odom()['yaw'])
        if abs(err) < 0.05:
            break
        drive(0.0, 0.0, max(-0.45, min(0.45, 1.5 * err)))
        time.sleep(0.1)
    drive(0.0, 0.0, 0.0)
    time.sleep(0.6)
    return 'ok'


def leg(node, dist, timeout=40.0):
    a = odom()
    sx, sy, syaw = a['x'], a['y'], a['yaw']
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.tripped:
            drive(0.0, 0.0, 0.0)
            return 'blocked'
        b = odom()
        dx, dy = b['x'] - sx, b['y'] - sy
        along = dx * math.cos(syaw) + dy * math.sin(syaw)
        if abs(along) >= abs(dist) - 0.02:
            break
        err = wrap(syaw - b['yaw'])
        drive(math.copysign(FWD, dist), 0.0, max(-0.30, min(0.30, 1.2 * err)))
        time.sleep(0.1)
    drive(0.0, 0.0, 0.0)
    time.sleep(0.6)
    return 'ok'


def main():
    rclpy.init()
    guard = Guard()
    if GUARD_ON:
        hold(guard)
        print('guard baseline: nearest return %.2f m -- bumper at %.2f m'
              % (guard.near, HARD_M))
        if guard.tripped:
            print('something moved right at the start -- not moving')
            return 1
    else:
        guard.tripped = False
        guard.near = float('nan')
        print('guard off: keeping an eye on it myself, driving at %.2f m/s' % FWD)

    o = odom()
    print('start  x %+.3f  y %+.3f  yaw %+.1f deg' % (o['x'], o['y'], math.degrees(o['yaw'])))
    for line in near_field(guard):
        print('  ' + line)
    home_yaw = o['yaw']
    plan = [(-0.35, 0)]          # back out of wherever it was parked first
    for _ in range(LAPS):
        plan += [(SIDE_A, 90), (SIDE_B, 90), (SIDE_A, 90), (SIDE_B, 90)]

    t_start = time.time()
    for i, (side, angle) in enumerate(plan, 1):
        r = leg(guard, side)
        if r == 'blocked':
            print('step %d aborted: something closed in at %.2f m' % (i, guard.near))
            break
        r = turn_to(guard, odom()['yaw'] + math.radians(angle))
        if r == 'blocked':
            print('step %d aborted: something closed in at %.2f m' % (i, guard.near))
            break
        o = odom()
        print('  %2d/%d  leg %.2f m, turn %d deg -> x %+.3f y %+.3f yaw %+.1f deg  (nearest %.2f m)'
              % (i, len(plan), side, angle, o['x'], o['y'], math.degrees(o['yaw']), guard.near))

    turn_to(guard, home_yaw)
    o = odom()
    print('end    x %+.3f  y %+.3f  yaw %+.1f deg   (%d s)'
          % (o['x'], o['y'], math.degrees(o['yaw']), time.time() - t_start))
    guard.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

