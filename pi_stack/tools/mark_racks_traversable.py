#!/usr/bin/env python3
"""Paint the scanned cargo racks as *traversable but expensive*.

A rack baked into the static map as a lethal obstacle has a nasty property:
the robot stands under it while lifting, so the planner sees the start cell
as occupied and refuses every plan ("Failed to create plan with tolerance of:
0.200000") -- that is exactly what stopped deliveries 2..4 in the
2026-11-20 rehearsal, after delivery 1 had already succeeded.

So keep the scanned rack clusters (offline they are the only real obstacles
we have) but paint them at ``--cost`` (default 100) instead of lethal, and
switch the map to ``mode: scale`` so the value survives into the costmap.
Walls stay lethal, so the free space still matches the field.

    python3 mark_racks_traversable.py --map field.pgm --yaml field.yaml
"""
import argparse
import io

import numpy as np

RACKS = {
    'A': (1.334, 0.321),
    'B': (1.935, 1.610),
    'C': (1.135, 1.460),
    'D': (1.835, 0.621),
}
RACK_DX, RACK_DY = 0.14, 0.35
RES = 0.05
ORIGIN = -0.35
PAD = 0.03


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='field.pgm')
    ap.add_argument('--yaml', default='field.yaml')
    ap.add_argument('--cost', type=int, default=100)
    args = ap.parse_args()

    raw = open(args.map, 'rb').read()
    i, toks = 0, []
    while len(toks) < 4:
        j = raw.find(b'\n', i)
        toks += raw[i:j].split()
        i = j + 1
    w, h = int(toks[1]), int(toks[2])
    img = np.frombuffer(raw[i:], dtype=np.uint8).reshape(h, w).copy()

    def px(v):
        return int(round((v - ORIGIN) / RES))

    painted = 0
    for cx, cy in RACKS.values():
        for ix in range(px(cx - RACK_DX / 2 - PAD), px(cx + RACK_DX / 2 + PAD)):
            for iy in range(px(cy - RACK_DY / 2 - PAD), px(cy + RACK_DY / 2 + PAD)):
                r = h - 1 - iy
                if 0 <= r < h and 0 <= ix < w and img[r, ix] < args.cost:
                    img[r, ix] = args.cost
                    painted += 1
    open(args.map, 'wb').write(b'P5\n%d %d\n255\n' % (w, h) + img.tobytes())

    yml = io.open(args.yaml, encoding='utf-8').read()
    if 'mode: scale' not in yml:
        yml = yml.replace('mode: trinary', 'mode: scale')
        io.open(args.yaml, 'w', encoding='utf-8', newline='\n').write(yml)
    print('painted %d cells at cost %d; yaml mode=%s'
          % (painted, args.cost,
             'scale' if 'mode: scale' in yml else 'trinary'))


if __name__ == '__main__':
    main()
