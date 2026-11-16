#!/usr/bin/env python3
"""Guard the rack layout tables.

The game manager, the map generator and the documentation all carry the four rack
centres.  They already disagreed once (a y-mirrored reading of the course drawing put
every rack 0.2-0.25 m off), and the failure is invisible in simulation because the sim
racks and the sim robot read the same table.  This test pins the numbers to the drawing
and to the course map, so a future edit cannot silently mirror or permute them again.

Ground truth: "QR Code and Gamefield.pdf", page 2 (simplified drawing), plotted at
420 dpi and calibrated on the 3020 x 2000 field box and the 800 x 1400 destination zone
(both read back to within 15 mm).  Page 3 (Game Field Map, with the A/B/C/D labels) is
the same drawing rotated 90 degrees clockwise, so:

    map(up)   = -x of the drawing        map(left) = -y of the drawing
    A = far side, robot's left   (small x, small y)
    B = START side, robot's right (large x, large y)
    C = far side, robot's right   (small x, large y)
    D = START side, robot's left  (large x, small y)

Run:  python tests/test_field_layout.py
"""

import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'tools'))

import make_field_map as mfm          # noqa: E402
import make_game_params as mgp        # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GAME_PARAMS = os.path.join(ROOT, 'src', 'game_manager', 'config', 'game_params.yaml')

# Measured centres, metres, drawing frame (origin bottom-left, x from the destination
# towards START, y up).
DRAWING = {
    'A': (1.334, 0.321),
    'B': (1.935, 1.610),
    'C': (1.135, 1.460),
    'D': (1.835, 0.621),
}
TOL = 0.06            # 60 mm: the drawing is legible to ~15 mm, allow for a re-measure
FIELD = (3.02, 2.00)
RACK_HALF = (0.07, 0.175)     # 140 x 350 mm portal frame


def parse_game_params(path):
    text = open(path, encoding='utf-8').read()
    out = {}
    for key in 'abcd':
        cx = float(re.search(rf'rack_{key}_cx:\s*([-\d.]+)', text).group(1))
        cy = float(re.search(rf'rack_{key}_cy:\s*([-\d.]+)', text).group(1))
        out[key.upper()] = (cx, cy)
    order = re.search(r'rack_order:\s*"([^"]*)"', text).group(1)
    return out, order


def close(a, b, tol=TOL):
    return abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol


def main():
    fails = []

    tables = {
        'tools/make_game_params.py RACK_CENTRES': mgp.RACK_CENTRES,
        'tools/make_field_map.py RACKS': mfm.RACKS,
    }
    tables['config/game_params.yaml'] = parse_game_params(GAME_PARAMS)[0]

    # 1. all tables identical
    ref_name, ref = next(iter(tables.items()))
    for name, table in tables.items():
        for k in 'ABCD':
            if table[k] != ref[k]:
                fails.append(f'{name}: rack {k} = {table[k]} but {ref_name} has {ref[k]}')

    # 2. every rack within TOL of the drawing, and the letters in the right quadrant
    for k, want in DRAWING.items():
        got = ref[k]
        if not close(got, want):
            fails.append(f'rack {k} = ({got[0]:.3f}, {got[1]:.3f}), drawing says '
                         f'({want[0]:.3f}, {want[1]:.3f}) - off by '
                         f'{abs(got[0] - want[0]) * 1000:.0f}/{abs(got[1] - want[1]) * 1000:.0f} mm')

    # 3. structure read off the Game Field Map, independent of the exact numbers
    if not ref['A'][0] < ref['B'][0] or not ref['C'][0] < ref['D'][0]:
        fails.append('A/C must be the far pair (small x) and B/D the START-side pair')
    if not ref['A'][1] < ref['B'][1] or not ref['D'][1] < ref['C'][1]:
        fails.append("A/D must be on the robot's left (small y) and B/C on its right")
    if not (ref['A'][0] < 1.6 and ref['C'][0] < 1.6 and ref['B'][0] > 1.6 and ref['D'][0] > 1.6):
        fails.append('A and C must be in the far half (x < 1.6), B and D in the START half')

    # 4. the frames must fit the field and leave room for the 0.32 m robot in front
    for k in 'ABCD':
        x, y = ref[k]
        if not (RACK_HALF[0] <= x <= FIELD[0] - RACK_HALF[0]):
            fails.append(f'rack {k} x={x:.3f} is outside the field')
        if not (RACK_HALF[1] <= y <= FIELD[1] - RACK_HALF[1]):
            fails.append(f'rack {k} y={y:.3f} would touch a side wall')
        approach_x = x + mgp.PLATE_TO_CENTER + mgp.CAMERA_FORWARD + mgp.APPROACH_RANGE[k]
        if not (mgp.FOOTPRINT <= approach_x <= FIELD[0] - mgp.FOOTPRINT):
            fails.append(f'rack {k}: approach pose x={approach_x:.3f} does not fit the field')

    # 5. the generated yaml must match the generator (no hand edit drifted away)
    order = parse_game_params(GAME_PARAMS)[1]
    if order.split(',') != mgp.ORDER:
        fails.append(f'game_params rack_order "{order}" != tool ORDER {",".join(mgp.ORDER)}')

    if fails:
        for f in fails:
            print('FAIL ' + f)
        print(f'\n{len(fails)} problem(s)')
        return 1
    print('rack layout OK: 4 racks match the course drawing and the Game Field Map')
    return 0


if __name__ == '__main__':
    sys.exit(main())
