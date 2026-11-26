"""Run the new line solver on a saved sweep, without ROS.

    python solve_lines_csv.py SCAN.csv [--mount 90] [--prior X Y YAW]

Prints the fitted lines and what _solve_by_lines makes of them, so a change to
the solver can be judged against frames that are already on disk.
"""
import argparse
import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(HERE, 'pi_stack', 'tools')
sys.path.insert(0, TOOLS)


def stub_modules():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[name] = m
        return m

    class _Any(object):
        def __init__(self, *a, **kw):
            pass

    mod('rclpy')
    mod('rclpy.node', Node=_Any)
    mod('rclpy.executors', ExternalShutdownException=Exception)
    mod('rclpy.qos', QoSProfile=_Any, ReliabilityPolicy=_Any)
    mod('geometry_msgs')
    mod('geometry_msgs.msg', TransformStamped=_Any, PoseStamped=_Any)
    mod('sensor_msgs')
    mod('sensor_msgs.msg', LaserScan=_Any)
    mod('std_msgs')
    mod('std_msgs.msg', String=_Any)
    mod('tf2_ros', Buffer=_Any, TransformListener=_Any, TransformBroadcaster=_Any)


def load(path):
    """Read deg,r... -- one row per beam, one r column per sweep."""
    out = []
    with open(path, 'r') as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            parts = line.split(',')
            try:
                vals = [float(p) for p in parts]
            except ValueError:
                continue
            if len(vals) < 2:
                continue
            rs = sorted(v for v in vals[1:] if math.isfinite(v))
            if not rs:
                continue
            out.append((math.radians(vals[0]), rs[len(rs) // 2]))
    return out


def to_base(rows, mount, mirror=True):
    mx, my, myaw = mount
    c, s = math.cos(myaw), math.sin(myaw)
    out = []
    for a, r in rows:
        if not math.isfinite(r) or r < 0.05:
            continue
        px, py = r * math.cos(a), r * math.sin(a)
        bx = c * px - s * py + mx
        by = s * px + c * py + my
        if mirror:
            by = -by
        out.append((bx, by, a))
    out.sort(key=lambda p: p[2])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--mount', type=float, default=90.0)
    ap.add_argument('--prior', type=float, nargs=3, default=[2.72, 1.00, 180.0])
    ap.add_argument('--no-mirror', dest='mirror', action='store_false')
    args = ap.parse_args()

    stub_modules()
    import lidar_pose as L

    rows = load(args.csv)
    pts = to_base(rows, (0.130, -0.040, math.radians(args.mount)), args.mirror)
    print('%s: %d rows, %d points' % (os.path.basename(args.csv), len(rows), len(pts)))
    lines = L.segments(pts)
    for ln in lines:
        ang = math.degrees(math.atan2(ln['n'][1], ln['n'][0]))
        print('  line %.2f m  normal %+7.1f deg  d %.3f  rms %.4f'
              % (ln['len'], ang, ln['d'], ln['rms']))

    ns = argparse.Namespace(fix_yaw=False, pin_yaw=None, line_gate=0.08,
                            strict=False, line_solve=True,
                            x0=0.0, y0=0.0, w=3.02, h=2.00,
                            publish=False, gate=False, debug=False)
    node = L.LidarPose.__new__(L.LidarPose)
    node.args = ns
    node.walls = [(-1.0, 0.0, -ns.x0), (1.0, 0.0, ns.x0 + ns.w),
                  (0.0, -1.0, -ns.y0), (0.0, 1.0, ns.y0 + ns.h)]
    node.last_pick = ()
    node.last_print = 0.0
    node.line_fixes = 0
    node.get_logger = lambda: types.SimpleNamespace(info=lambda m: print('  ' + m),
                                                    warn=lambda m: None)
    prior = (args.prior[0], args.prior[1], math.radians(args.prior[2]))
    pose, axes = L.LidarPose._solve_by_lines(node, lines, prior)
    if pose is None:
        print('  -> no pose')
        return 1
    print('  -> pose (%.3f, %.3f, %+.2f deg) on %d axis/axes, walls %s'
          % (pose[0], pose[1], math.degrees(pose[2]), axes, node.last_pick))
    print('     prior was (%.3f, %.3f, %+.2f deg)'
          % (prior[0], prior[1], math.degrees(prior[2])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
