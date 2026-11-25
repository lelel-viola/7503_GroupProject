#!/usr/bin/env python3
"""Drive a small self-contained mapping pattern: spin, nudge, spin, nudge, spin.

One full turn at 0.45 rad/s with the lidar at 10 Hz gives slam_toolbox ~140
scans of the same room from one viewpoint, which is enough to close a loop on
its own matching.  Two extra viewpoints 0.4 m apart then give it a baseline so
the obstacles are seen from more than one angle.

Everything is closed-loop on the odometry (the same /odom_raw the page shows),
not on sleep times, so a slow start or a slipping wheel does not skew the result.
"""
import json
import math
import sys
import time
import urllib.request

BASE = 'http://127.0.0.1:8097'
SPIN = 0.45          # rad/s
FWD = 0.10           # m/s
LEG = 0.40           # m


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


def spin(turns=1.0, timeout=40.0):
    start = odom()['yaw']
    target = turns * 2 * math.pi
    done = 0.0
    prev = 0.0
    t0 = time.time()
    while time.time() - t0 < timeout:
        cur = wrap(odom()['yaw'] - start)
        d = cur - prev
        if d < -math.pi:
            d += 2 * math.pi
        elif d > math.pi:
            d -= 2 * math.pi
        done += d
        prev = cur
        if done >= target - 0.05:
            break
        drive(0.0, 0.0, SPIN)
        time.sleep(0.1)
    drive(0.0, 0.0, 0.0)
    time.sleep(0.6)
    return done


def leg(dist, timeout=25.0):
    a = odom()
    sx, sy, syaw = a['x'], a['y'], a['yaw']
    t0 = time.time()
    while time.time() - t0 < timeout:
        b = odom()
        dx, dy = b['x'] - sx, b['y'] - sy
        along = dx * math.cos(syaw) + dy * math.sin(syaw)
        if abs(along) >= abs(dist) - 0.01:
            break
        err = wrap(syaw - b['yaw'])
        vz = max(-0.35, min(0.35, 1.2 * err))
        drive(math.copysign(FWD, dist), 0.0, vz)
        time.sleep(0.1)
    drive(0.0, 0.0, 0.0)
    time.sleep(0.6)
    b = odom()
    return math.hypot(b['x'] - sx, b['y'] - sy)


def main():
    o = odom()
    print('start pose  x %+.3f  y %+.3f  yaw %+.1f deg'
          % (o['x'], o['y'], math.degrees(o['yaw'])))
    for i, step in enumerate(('spin', 'forward', 'spin', 'back', 'spin'), 1):
        if step == 'spin':
            got = spin(1.0)
            print('  %d spin    -> %+6.1f deg' % (i, math.degrees(got)))
        elif step == 'forward':
            got = leg(LEG)
            print('  %d forward -> %.3f m' % (i, got))
        else:
            got = leg(-LEG)
            print('  %d back    -> %.3f m' % (i, got))
    o = odom()
    print('end pose    x %+.3f  y %+.3f  yaw %+.1f deg'
          % (o['x'], o['y'], math.degrees(o['yaw'])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
