#!/usr/bin/env python3
"""Measure whether a 360 degree turn in odometry really is 360 degrees.

The mapping runs smear each scan into a fan, which is what you see when the
rotation the robot reports is not the rotation it actually did: every scan is
drawn at a slightly wrong heading and the returns fan out instead of stacking.

This drives two full turns, closed on the odometry, and after each turn it
compares the lidar profile against the one from the start.  If odometry is
right the profile comes back on top of itself; if it is short or long the
correlation peak shows the leftover angle, and the size of that leftover per
turn is the scale error.
"""
import json
import math
import sys
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BASE = 'http://127.0.0.1:8097'
SPIN = 0.45
NGRID = 360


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


class Snapper(Node):
    def __init__(self):
        super().__init__('spin_scale')
        self.frames = []
        self.create_subscription(LaserScan, '/scan_fixed', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        self.frames.append((msg.angle_min, msg.angle_increment, list(msg.ranges)))
        if len(self.frames) > 40:
            self.frames.pop(0)

    def profile(self, n=8):
        """Median-free mean profile on a coarse grid: what is near, in which direction."""
        if not self.frames:
            return None
        acc = [0.0] * NGRID
        cnt = [0] * NGRID
        for amin, ainc, rng in self.frames[-n:]:
            for i, r in enumerate(rng):
                if not math.isfinite(r) or r <= 0.05 or r >= 12.0:
                    continue
                a = (amin + i * ainc + math.pi) % (2 * math.pi) - math.pi
                b = int((a + math.pi) / (2 * math.pi / NGRID)) % NGRID
                acc[b] += r
                cnt[b] += 1
        out = []
        for b in range(NGRID):
            out.append(acc[b] / cnt[b] if cnt[b] else 0.0)
        return out


def shift_of(a, b):
    """Circular cross-correlation of the two inverse-range profiles, in degrees."""
    def centred(p):
        m = sum(p) / len(p)
        return [v - m for v in p]
    a2, b2 = centred(a), centred(b)
    best, bestv = 0, -1e18
    for s in range(NGRID):
        v = sum(a2[i] * b2[(i + s) % NGRID] for i in range(NGRID))
        if v > bestv:
            bestv, best = v, s
    return best if best <= NGRID // 2 else best - NGRID


def main():
    rclpy.init()
    node = Snapper()
    t0 = time.time()
    while time.time() - t0 < 4:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not node.frames:
        print('no scans on /scan_fixed -- is scan_fix running?')
        return 1

    base = node.profile()
    print('baseline profile taken from %d frames' % len(node.frames))

    for k in (1, 2):
        start = odom()['yaw']
        done, prev = 0.0, 0.0
        t0 = time.time()
        while time.time() - t0 < 40:
            cur = wrap(odom()['yaw'] - start)
            d = cur - prev
            if d < -math.pi:
                d += 2 * math.pi
            elif d > math.pi:
                d -= 2 * math.pi
            done += d
            prev = cur
            if done >= 2 * math.pi - 0.05:
                break
            drive(0.0, 0.0, SPIN)
            time.sleep(0.1)
        drive(0.0, 0.0, 0.0)
        time.sleep(1.2)
        node.frames.clear()
        t1 = time.time()
        while time.time() - t1 < 2.5:
            rclpy.spin_once(node, timeout_sec=0.2)
        prof = node.profile()
        if prof is None:
            print('turn %d: no scan after stopping' % k)
            continue
        s = shift_of(base, prof)
        print('turn %d: odom says %+6.1f deg, lidar says the room moved %+6.1f deg '
              '(residual %+6.1f deg)' % (k, math.degrees(done), s, s))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
