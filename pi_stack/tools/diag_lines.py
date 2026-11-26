"""Why did the fit find no lines?  Print every candidate segment, unfiltered.

    python diag_lines.py SCAN.csv [--mount 90] [--no-mirror]

Each row shows the raw segment statistics next to the thresholds the fit uses,
so a frame that is all fragments is distinguishable from one rejected by rms.
"""
import argparse
import math
import os
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                'pi_stack', 'tools'))


def stub_modules():
    """lidar_pose imports ROS at module level; the fit itself needs none of it."""
    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[name] = m

    class _Any(object):
        def __init__(self, *a, **kw):
            pass

    mod('rclpy')
    mod('rclpy.node', Node=_Any)
    mod('rclpy.executors', ExternalShutdownException=Exception)
    mod('rclpy.qos', QoSProfile=_Any, ReliabilityPolicy=_Any)
    mod('geometry_msgs')
    mod('geometry_msgs.msg', TransformStamped=_Any)
    mod('sensor_msgs')
    mod('sensor_msgs.msg', LaserScan=_Any)
    mod('std_msgs')
    mod('std_msgs.msg', String=_Any)
    mod('tf2_ros', Buffer=_Any, TransformListener=_Any, TransformBroadcaster=_Any)


stub_modules()
import lidar_pose as L  # noqa: E402


def load(path):
    out = []
    with open(path, 'r') as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                vals = [float(p) for p in line.split(',')]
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
    ap.add_argument('--no-mirror', dest='mirror', action='store_false')
    args = ap.parse_args()

    rows = load(args.csv)
    pts = to_base(rows, (0.130, -0.040, math.radians(args.mount)), args.mirror)
    rr = [math.hypot(p[0], p[1]) for p in pts]
    print('%s: %d points, range %.2f..%.2f m'
          % (os.path.basename(args.csv), len(pts), min(rr), max(rr)))

    arcs, cur = [], []
    for p in pts:
        if not cur:
            cur = [p]
            continue
        prev = cur[-1]
        gap = abs(L.wrap(p[2] - prev[2]))
        jump = abs(math.hypot(p[0], p[1]) - math.hypot(prev[0], prev[1]))
        if jump > L.SEG_JUMP or gap > math.radians(L.SEG_GAP):
            arcs.append(cur)
            cur = [p]
        else:
            cur.append(p)
    if cur:
        arcs.append(cur)
    print('%d raw arcs; thresholds rms<=%.3f len>=%.2f pts>=%d'
          % (len(arcs), L.LINE_RMS, L.LINE_MIN_LEN, L.LINE_MIN_PTS))

    shown = 0
    for arc in arcs:
        if len(arc) < 4:
            continue
        for seg in L.best_split(arc):
            nx, ny, d, rms, length = L.fit_line(seg)
            ang = math.degrees(math.atan2(ny, nx))
            ok = (rms <= L.LINE_RMS and length >= L.LINE_MIN_LEN
                  and len(seg) >= L.LINE_MIN_PTS)
            print('  %-4s pts %3d  len %5.2f  rms %6.4f  normal %+7.1f  d %6.3f'
                  % ('KEEP' if ok else 'drop', len(seg), length, rms, ang, d))
            shown += 1
    if not shown:
        print('  not even one 4-point straight run')
    return 0


if __name__ == '__main__':
    sys.exit(main())
