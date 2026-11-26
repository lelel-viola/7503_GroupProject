"""Why did the solver not see that wall?  One saved sweep in, a verdict per arc out.

    python why_reject.py SCAN.csv [--mount 90] [--no-mirror]

Every arc the segmenter cuts is listed with its point count, span, and -- after
best_split -- the length / rms of each piece, plus the threshold that threw it
away.  Written because the dashboard clearly shows returns off the west barrier
while the solver insists it has one line and no fix.
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(HERE, 'pi_stack', 'tools')
sys.path.insert(0, TOOLS)

from solve_lines_csv import load, to_base, stub_modules


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--mount', type=float, default=90.0)
    ap.add_argument('--no-mirror', dest='mirror', action='store_false')
    args = ap.parse_args()

    stub_modules()
    import lidar_pose as L

    rows = load(args.csv)
    pts = to_base(rows, (0.130, -0.040, math.radians(args.mount)), args.mirror)
    print('%s: %d beams, %d usable' % (os.path.basename(args.csv), len(rows), len(pts)))
    print('thresholds: SEG_JUMP %.2f m, SEG_GAP %.1f deg, LINE_RMS %.3f, '
          'LINE_MIN_PTS %d, LINE_MIN_LEN %.2f'
          % (L.SEG_JUMP, L.SEG_GAP, L.LINE_RMS, L.LINE_MIN_PTS, L.LINE_MIN_LEN))

    # same arc cutting as segments(), but keep the rejects instead of dropping them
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

    print('\n%d arcs' % len(arcs))
    keep = 0
    for i, arc in enumerate(arcs):
        bx = sum(p[0] for p in arc) / len(arc)
        by = sum(p[1] for p in arc) / len(arc)
        span = math.hypot(arc[-1][0] - arc[0][0], arc[-1][1] - arc[0][1])
        rs = [math.hypot(p[0], p[1]) for p in arc]
        print('\narc %d: %d pts, chord %.2f m, r %.2f..%.2f m, centre (%+.2f, %+.2f)'
              % (i + 1, len(arc), span, min(rs), max(rs), bx, by))
        if len(arc) < L.LINE_MIN_PTS:
            print('    dropped: %d pts < LINE_MIN_PTS %d' % (len(arc), L.LINE_MIN_PTS))
            continue
        for j, seg in enumerate(L.best_split(arc)):
            nx, ny, d, rms, length = L.fit_line(seg)
            ang = math.degrees(math.atan2(ny, nx))
            why = []
            if len(seg) < L.LINE_MIN_PTS:
                why.append('%d pts' % len(seg))
            if length < L.LINE_MIN_LEN:
                why.append('len %.2f < %.2f' % (length, L.LINE_MIN_LEN))
            if rms > L.LINE_RMS:
                why.append('rms %.3f > %.3f' % (rms, L.LINE_RMS))
            print('    piece %d: %2d pts, len %.2f m, normal %+.0f deg, '
                  'dist %.3f m, rms %.4f  -> %s'
                  % (j + 1, len(seg), length, ang, abs(d), rms,
                     'KEPT' if not why else 'drop: ' + ', '.join(why)))
            if not why:
                keep += 1
    print('\n%d of %d arcs would become lines' % (keep, len(arcs)))


if __name__ == '__main__':
    main()
