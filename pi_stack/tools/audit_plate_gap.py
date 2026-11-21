"""Carried-rack clearance audit.

Racks move: a rack that has been lifted is no longer an obstacle at its nominal
spot, and once delivered it stands in a drop slot instead.  Measuring against
the fixed nominal table (as the first version did) reports "collisions" with
racks that are simply not there any more - so the timeline comes from the log.
"""
import csv
import math
import re
import sys

sys.path.insert(0, r'C:/Users/anchmy/AppData/Local/Temp/apply7503/pi_stack/src/game_manager')
from game_manager.motion import _rect_hits   # noqa: E402

RACKS = {'A': (1.334, 0.321), 'B': (1.935, 1.610),
         'C': (1.135, 1.460), 'D': (1.835, 0.621)}
RX, RY = 0.07, 0.175
HX, HY = 0.1245, 0.1045
PX, PY = 0.075, 0.180
PLATE = 0.074
CARRY = ('LIFT_UP', 'DRIVE_TO_DEST', 'DOCK_SLOT', 'LIFT_DOWN')


def gap(ahx, ahy, ax, ay, bhx, bhy, bx, by):
    """Signed separation between two axis-aligned boxes (<=0 means touching)."""
    dx = abs(ax - bx) - (ahx + bhx)
    dy = abs(ay - by) - (ahy + bhy)
    if dx <= 0 and dy <= 0:
        return max(dx, dy)                       # negative: overlap depth
    if dx > 0 and dy > 0:
        return math.hypot(dx, dy)                # diagonal corner-to-corner
    return max(dx, dy)                           # one axis already separated


rows = list(csv.DictReader(open(sys.argv[1], newline='', encoding='utf-8',
                                errors='replace')))
LOG = sys.argv[2] if len(sys.argv) > 2 else None
up_at, slot_of = {}, {}
if LOG:
    order, slot, picked = [], {}, []
    for line in open(LOG, encoding='utf-8', errors='replace'):
        m = re.search(r'\[([0-9.]+)\].*?: (.*)', line)
        if not m:
            continue
        tt, msg = float(m.group(1)), m.group(2)
        q = re.search(r'rack QR confirmed: RACK([A-D])', msg)
        if q:
            up_at[q.group(1)] = tt
            order.append(q.group(1))
        d = re.search(r'drop slot (\d) at \(([0-9.]+), ([0-9.]+)\)', msg)
        if d:
            slot[int(d.group(1)) - 1] = (float(d.group(2)), float(d.group(3)))
    for i, letter in enumerate(order):
        if i in slot:
            slot_of[letter] = slot[i]
T0 = float(rows[0]['t']) if rows else 0.0
worst_wall = (9.9, None, None)          # closest approach to any of the four walls
worst_body = (9.9, None, None)
worst_plate = (9.9, None, None)
n_carry = 0
hits_body = hits_plate = 0
# the walls are at x=0, x=3.02, y=0, y=2.00; a box centre must keep hx/hy clear
WALLS = ((0.0, 'x-'), (3.02, 'x+'), (0.0, 'y-'), (2.00, 'y+'))
for r in rows:
    st = (r.get('state') or '').strip()
    try:
        x, y, yaw = float(r['x']), float(r['y']), float(r['yaw'])
        t = float(r['t'])
    except (KeyError, ValueError):
        continue
    carrying = st in CARRY
    n_carry += carrying
    wx = min(x - HX, 3.02 - HX - x)
    wy = min(y - HY, 2.00 - HY - y)
    if min(wx, wy) < worst_wall[0]:
        worst_wall = (min(wx, wy), 'x' if wx < wy else 'y', t)
    world = []                                    # where the racks actually are
    for letter, (cx, cy) in RACKS.items():
        if letter in up_at and T0 + t >= up_at[letter]:
            if letter in slot_of:                 # delivered: stands in the slot
                world.append((letter, slot_of[letter][0], slot_of[letter][1]))
            continue                              # on the plate: not an obstacle
        world.append((letter, cx, cy))
    for k, cx, cy in world:
        if math.hypot(cx - x, cy - y) < 0.32:      # under it / right next to it
            continue
        if _rect_hits(x, y, yaw, cx, cy, RX, RY, HX, HY):
            hits_body += 1
            gb = -1.0
        else:
            gb = gap(RX, RY, x, y, HX, HY, cx, cy)
        if gb < worst_body[0]:
            worst_body = (gb, k, t)
        if carrying:
            px = x + PLATE * math.cos(yaw)
            py = y + PLATE * math.sin(yaw)
            if _rect_hits(px, py, yaw, cx, cy, RX, RY, PX, PY):
                hits_plate += 1
                gp = -1.0
            else:
                gp = gap(RX, RY, px, py, PX, PY, cx, cy)
            if gp < worst_plate[0]:
                worst_plate = (gp, k, t)

print(f'samples: {len(rows)}   carrying: {n_carry}')
print(f'worst wall clearance: {worst_wall[0]:+.3f} m on {worst_wall[1]} wall at t={worst_wall[2]} s')
print(f'chassis overlap hits: {hits_body}   worst gap {worst_body[0]:+.3f} m '
      f'({worst_body[1]} @ t={worst_body[2]} s)')
print(f'plate   overlap hits: {hits_plate}   worst gap {worst_plate[0]:+.3f} m '
      f'({worst_plate[1]} @ t={worst_plate[2]} s)')
