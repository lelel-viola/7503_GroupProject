#!/usr/bin/env python3
"""Work out the jig pose and the map->odom transform for the game field.

The car is parked in a screw-on jig so that the mapping run and the match use the
same physical pose.  This tool turns the measured jig clearance into

  * the (x, y, yaw) of the car centre in field coordinates, and
  * the static transform publisher command that makes map->odom that pose.

Field frame: origin at the corner of the field, x along the 3.02 m side towards
the destination zone, y along the 2.00 m side, yaw counter-clockwise.

    python3 tools/field_calibrate.py --gap 0.010 --y 1.0500
    python3 tools/field_calibrate.py --gap 0.010 --y 1.0500 --run
"""
import argparse
import math
import sys

FIELD = (3.020, 2.000)
# base_link is 200 x 138 mm, the wheels stick out to 229 x 194 mm.
HALF_X = 0.1145          # 229 / 2, the rolling envelope, not the plate
HALF_Y = 0.0970          # 194 / 2


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gap', type=float, default=0.010,
                    help='clearance between the car and the jig block, metres')
    ap.add_argument('--y', type=float, default=1.0500,
                    help='car centre y in field coordinates, metres')
    ap.add_argument('--wall', type=float, default=FIELD[0],
                    help='x of the wall the car is pushed against (default 3.02)')
    ap.add_argument('--yaw', type=float, default=math.pi,
                    help='heading at the jig pose, radians (default pi, facing -x)')
    ap.add_argument('--start-qr', nargs=2, type=float, default=[2.46, 1.36],
                    metavar=('X', 'Y'), help='START plate position')
    ap.add_argument('--fov-half', type=float, default=0.31,
                    help='half field of view, radians (990 px fx -> 0.31)')
    ap.add_argument('--run', action='store_true',
                    help='also start static_transform_publisher')
    a = ap.parse_args()

    x = a.wall - HALF_X - a.gap
    print('jig pose: x %.4f  y %.4f  yaw %.5f' % (x, a.y, a.yaw))
    print('  x = %.3f wall - %.4f half length - %.3f gap' % (a.wall, HALF_X, a.gap))

    # Where the START plate sits relative to the parked car.
    dx = a.start_qr[0] - x
    dy = a.start_qr[1] - a.y
    dist = math.hypot(dx, dy)
    rel = math.atan2(dy, dx) - a.yaw
    while rel > math.pi:
        rel -= 2 * math.pi
    while rel < -math.pi:
        rel += 2 * math.pi
    print('START plate: %.3f m away, bearing %+.1f deg from the nose' % (dist, math.degrees(rel)))
    if abs(rel) <= a.fov_half:
        print('  -> already inside the %.0f deg cone, no sweep needed' % math.degrees(a.fov_half))
    else:
        need = abs(rel) - a.fov_half
        print('  -> sweep %.1f deg (%.1f s at 0.35 rad/s)' % (math.degrees(need), need / 0.35))

    # Clearance from the driving line to the first rack to the START post.
    print('clearance to the START post on the way to the racks: %.3f m'
          % (abs(a.start_qr[1] - a.y) - 0.045 - HALF_Y))

    cmd = ('ros2 run tf2_ros static_transform_publisher '
           '--x %.4f --y %.4f --z 0 --roll 0 --pitch 0 --yaw %.5f '
           '--frame-id map --child-frame-id odom' % (x, a.y, a.yaw))
    print('\nstatic map->odom:\n  %s' % cmd)

    if a.run:
        import subprocess
        print('\nstarting the publisher (Ctrl-C to stop)')
        subprocess.call(cmd, shell=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
