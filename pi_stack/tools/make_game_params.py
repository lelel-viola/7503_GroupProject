#!/usr/bin/env python3
"""Generate game_manager/config/game_params.yaml from the rack centres.

*** DO NOT RUN THIS ON THE CURRENT FIELD FILE (2026-11-25). ***
The shipped game_params.yaml is hand-maintained and its approach column does NOT
match what this script derives: `derive()` puts the plate on the +x face
(`x = cx + sign * (PLATE_TO_CENTER + ...)` with sign = +1 for every rack, since
FACE_YAW is all pi), while the plates really sit on the -x face, so every
rack_*_x comes out 2 * PLATE_TO_CENTER = 0.148 m too far towards the START zone.
Check before trusting it:

    cx - PLATE_TO_CENTER + CAMERA_FORWARD + stop_range  ==  rack_<k>_x

for A that is 1.119 - 0.074 + 0.1086 + 0.52 = 1.6736, which is what the field
file says.  Running the generator would silently produce 1.8216 and the chassis
would stop 15 cm short of every rack.  The numbers below are kept in sync with
the field file so a future reader is not misled by 0.44 / 0.42.

Edit RACK_CENTRES below (or pass --centres) after measuring the real field with a
tape measure, then run

    python3 tools/make_game_params.py            # writes the yaml, prints a clearance table
    python3 tools/make_game_params.py --check    # only print the table

The script derives, for every rack,
  * the Nav2 APPROACH pose  - robot stops with the rack's QR plate `approach_range`
                              metres in front of the camera, heading -x (towards the
                              destination), i.e. on the START side of the rack;
  * the docking line        - rack centre + direction the robot drives into it;
and for every delivery
  * the drop pose           - robot (= rack) centre when the rack is released;
  * the staging pose        - `stage_distance` m behind the drop pose.
Then it checks the 0.32 x 0.32 m robot footprint against the walls and the racks that
are standing there at that moment, so a layout that cannot work is reported here and
not on the field.

Frame: map frame of the course drawing -- origin bottom-left, x from the destination
(x = 0) towards the START zone (x = 3.02), y up, right handed.  Seen from the START
zone looking at the destination, A and D are on the robot's LEFT (small y).
"""
import argparse
import math
import os
import sys

FIELD = (3.02, 2.00)
DEST_ZONE = (0.0, 0.8, 0.3, 1.7)          # x_min, x_max, y_min, y_max
FOOT_HX, FOOT_HY = 0.1244, 0.1045          # CAR CAD 2026-11-18: 0.229 x 0.189 m + 10 mm a side
FOOTPRINT = FOOT_HX                        # kept for older callers that want one number

# ----------------------------------------------------------------- measured / estimated data
# Rack centres (x, y) in metres.  ESTIMATES from the course drawing + Game Field Map +
# demo video.  >>> MEASURE THEM ON THE REAL FIELD <<<
# Measured on the course drawing "QR Code and Gamefield.pdf" (page 2, plotted at
# 420 dpi and calibrated against the 3020 x 2000 field box and the 800 x 1400
# destination zone, both of which read back to within 15 mm).  The previous values
# in this file were a y-mirrored reading of the same drawing, i.e. every rack was
# 0.2-0.25 m off in y; see docs/FIX_NOTES.md, 2026-11-17.
# Measured off page 2 of the organisers' drawing (3020 x 2000 mm field): the four
# hatched blocks were found as dark-pixel blobs in a 4x render and converted with the
# field border as the scale (0.3142 px/mm).  C is pinned by the drawing's own 130.00
# dimension -- its 350 mm body sits 130 mm off the y = 0 edge, so its centre is at
# 130 + 175 = 305 mm, not the 331 mm the blob's outline inflated it to.
RACK_CENTRES = {
    'A': (1.119, 0.519),
    'B': (1.817, 1.366),
    'C': (1.314, 1.695),
    'D': (1.922, 0.368),
}
RACK_DEPTH = 0.14        # x extent (the QR face is on the +x side, towards START)
RACK_WIDTH = 0.35        # y extent, legs included
PLATE_TO_CENTER = 0.074
# How far the code sits off the rack's centre line, along the front face.  0 = centred.
# The real racks clip the plate to one end of the top board: measure and put the number here.
QR_OFFSET_Y = 0.0
# The printed holder clips into a slot on the top board; that slot is not in the same
# place on every rack (photos: ~37 % vs ~47 % along the board).  Measure each one and
# put the signed number here; 0.0 falls back to QR_OFFSET_Y.
QR_OFFSET_PER_RACK = {'A': 0.0, 'B': 0.0, 'C': 0.0, 'D': 0.0}  # QR plate (front face) -> rack centre  (depth / 2 + plate thickness)
CAMERA_FORWARD = 0.1086  # camera optical centre x on base_link (CAR CAD 2026-11-18)
# The camera CANNOT be tilted (mechanical constraint, 2026-11-20), so keep it level
# and instead acquire the plate from farther away: with a level camera at 0.1317 m
# the 0.2325 m plate stays inside the +/-13.7 deg vertical view only beyond ~0.41 m
# (camera to plate).  APPROACH_RANGE / STOP_RANGE below are set so that the scan and
# the servo both happen inside that band, and only the last ~0.33 m is dead reckoned.
CAMERA_PITCH = 0.0
# Camera -> plate distance at the Nav2 goal.  A single value for every rack: with the
# corrected centres no approach pose needs to stop closer (see the clearance table).
APPROACH_RANGE = {'A': 0.52, 'B': 0.52, 'C': 0.52, 'D': 0.52}
FACE_YAW = {'A': math.pi, 'B': math.pi, 'C': math.pi, 'D': math.pi}   # A comes in on its back face
# Optional sidestep per rack.  A needs one: its station sits 0.30 m south of D and
# the car is 0.209 m wide, so the nominal gap to D's leg is only 20 mm - less than
# the 50 mm Nav2 arrival error, and in A-B-C-D order D is still standing when A is
# picked.  Parking 0.10 m further south keeps the wall clearance at 0.117 m and
# leaves 0.12 m to D; the mecanum servo closes the 0.10 m sideways on the way in.
APPROACH_DY = {'A': -0.132, 'B': 0.0, 'C': 0.0, 'D': 0.0}
STOP_RANGE = 0.52        # visual servo stops when the plate is this far ahead of the camera
                         # (0.52 is the value the whole mission was replayed at over five
                         #  seeds: 4/4 every time, 153.6-156.0 s.  0.35 put the plate at
                         #  elev 16.0 deg, past the 13.75 deg half view, so the node fell
                         #  into its creep search and hit the racks 16 times in 13.7 s --
                         #  see docs/HANDOVER 5.7.  Keep this equal to APPROACH_RANGE.)
                         # (0.44 keeps the plate inside the +/-13.7 deg vertical view;
                         # (the plate is 232 mm up and the camera sits at 132 mm looking level,
                         #  so anything closer than 0.27 m is above the top of the frame)
# Rear docking: both faces of a rack carry the same plate, so a rack whose front face is
# unreadable can be entered from behind.  The robot has to turn 180 deg first, and it may
# only turn on a pad where the swept disc (0.14 x 0.35 m rack on the fork) touches nothing.
SPIN_R = 0.19            # swept radius when spinning with a rack
REAR_PAD_BACK = 0.474    # pad distance behind the rack centre: 0.074 + 0.40 approach
# 这一站离牌面 0.29 m、仰角 0.33 rad，Pi Camera 3 的上沿 0.40 rad：只剩 0.07 rad。
# 到位冲过 6 cm 牌就出画，所以 WAIT_RACK_QR 里补了一次“后退 0.11 m 重新入画”。
STAGE_DISTANCE = 0.30
# Drop centres, filled in this order.  Rack footprint stays inside the zone.
SLOTS = [(0.42, 0.535), (0.67, 0.535), (0.42, 1.30), (0.67, 1.30)]
# Visiting order -- MANDATORY alphabetical A-B-C-D (course requirement, told to
# the team; the written brief never spells it out, which is exactly why the
# guard below exists).  Do not reorder: a non-alphabetical run is a rule breach,
# even though the sweep (tools/order_study.py) shows D-C-A-B would be cheaper:
#   D,C,A,B 115.6 s   A,B,C,D 120.8 s (this one, with the A approach offset)
# Alphabetical costs ~5 s because the first two racks go into the two far slots
# and every later trip has to pass them; the slot picker keeps C in the north row
# and D in the south row so no trip crosses the field diagonally.
ORDER = ['A', 'B', 'C', 'D']
if ORDER != ['A', 'B', 'C', 'D']:
    raise SystemExit(
        "rack_order must be alphabetical A,B,C,D: the course requires it. "
        "See docs/FIX_NOTES.md section 19.")


def rack_box(cx, cy):
    return (cx - RACK_DEPTH / 2, cx + RACK_DEPTH / 2, cy - RACK_WIDTH / 2, cy + RACK_WIDTH / 2)


def footprint_clearance(x, y, yaw, boxes):
    """Smallest gap (m) between the robot rectangle and walls / boxes; negative = overlap.

    The rectangle is the real chassis (0.229 x 0.194 m) grown by 10 mm a side, the same
    shape Nav2 uses.  It used to be a 0.32 m square, which under-reported every approach
    by ~36% and pushed APPROACH_RANGE down to 0.30 m for no physical reason.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    n = 41
    for i in range(n):
        t = -FOOT_HY + 2 * FOOT_HY * i / (n - 1)
        pts += [(FOOT_HX, t), (-FOOT_HX, t), (t, FOOT_HY), (t, -FOOT_HY)]
    best = 1e9
    for px, py in pts:
        wx, wy = x + c * px - s * py, y + s * px + c * py
        best = min(best, wx, FIELD[0] - wx, wy, FIELD[1] - wy)
        for (x0, x1, y0, y1) in boxes:
            dx = max(x0 - wx, 0.0, wx - x1)
            dy = max(y0 - wy, 0.0, wy - y1)
            if dx == 0.0 and dy == 0.0:
                inside = min(wx - x0, x1 - wx, wy - y0, y1 - wy)
                best = min(best, -inside)
            else:
                best = min(best, math.hypot(dx, dy))
    return best


def _disc_clear(x, y, boxes, walls=True):
    """Gap (m) from a spinning robot on (x, y) to the nearest rack box / wall."""
    best = 1e9
    if walls:
        best = min(best, x, FIELD[0] - x, y, FIELD[1] - y)
    for (x0, x1, y0, y1) in boxes:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        best = min(best, math.hypot(dx, dy) if (dx or dy) else -1e9)
    return best


def rear_pad(k, centres):
    """Pad behind rack `k` where a 180 deg spin clears everything (None if impossible)."""
    cx, cy = centres[k]
    others = [rack_box(*centres[j]) for j in centres if j != k]
    for back in (REAR_PAD_BACK, REAR_PAD_BACK + 0.10, REAR_PAD_BACK + 0.20):
        for dy in (0.0, 0.06, -0.06, 0.12, -0.12, 0.18, -0.18, 0.24, -0.24, 0.30, -0.30):
            x, y = cx - back, cy + dy
            if _disc_clear(x, y, others) >= SPIN_R + 0.03:
                return (round(x, 3), round(y, 3), 0.0)   # facing +x, i.e. into the back face
    return None


def derive(centres):
    out = {'approach': {}, 'slots': [], 'rear': {}}
    for k in ORDER:
        cx, cy = centres[k]
        # A sits only 0.803 m from D along x, and the docking needs 0.85 m once the
        # back-off is added, so its +x lane is 1-2 cm short: approaching from +x makes
        # the chassis graze D during the dock.  A therefore comes in on its back face
        # (-x side), where the neighbouring rack is 0.8 m away in the other direction.
        yaw = FACE_YAW[k]
        sign = 1.0 if abs(yaw - math.pi) < 0.1 else -1.0
        x = cx + sign * (PLATE_TO_CENTER + CAMERA_FORWARD + APPROACH_RANGE[k])
        y = cy + APPROACH_DY[k]
        out['approach'][k] = (round(x, 3), round(y, 3), yaw)
        pad = rear_pad(k, centres)
        if pad is not None:
            out['rear'][k] = pad
    for (sx, sy) in SLOTS:
        out['slots'].append({'drop': (sx, sy, math.pi), 'stage': (round(sx + STAGE_DISTANCE, 3), sy, math.pi)})
    return out


def check(centres, d):
    rows, ok = [], True
    for i, k in enumerate(ORDER):
        later = [rack_box(*centres[j]) for j in ORDER[i:]]            # still standing (incl. target)
        done = [rack_box(*SLOTS[j]) for j in range(i)]                # already delivered
        x, y, yaw = d['approach'][k]
        rows.append((f'approach {k}', x, y, footprint_clearance(x, y, yaw, later + done)))
        pad = d['rear'].get(k)
        if pad is not None:
            rows.append((f'rear pad {k}', pad[0], pad[1], _disc_clear(pad[0], pad[1], later + done) - SPIN_R))
        sl = d['slots'][i]
        others = [rack_box(*centres[j]) for j in ORDER[i + 1:]] + done
        for tag in ('stage', 'drop'):
            x, y, yaw = sl[tag]
            rows.append((f'{tag} slot {i + 1}', x, y, footprint_clearance(x, y, yaw, others)))
        bx = rack_box(*SLOTS[i])
        if not (DEST_ZONE[0] <= bx[0] and bx[1] <= DEST_ZONE[1] and DEST_ZONE[2] <= bx[2] and bx[3] <= DEST_ZONE[3]):
            print(f'  !! slot {i + 1}: the rack footprint is not inside the destination zone')
            ok = False
    print(f'{"pose":<16}{"x":>7}{"y":>7}   clearance (m)')
    for name, x, y, c in rows:
        flag = 'COLLIDES' if c < 0 else ('tight' if c < 0.03 else 'ok')
        if c < 0:
            ok = False
        print(f'{name:<16}{x:7.3f}{y:7.3f}   {c:7.3f}  {flag}')
    return ok


def fmt(v):
    return f'{v:.4f}'


def write_yaml(path, centres, d):
    lines = []
    w = lines.append
    w('# AUTO-GENERATED by tools/make_game_params.py -- edit the script, not this file.')
    w('#')
    w('# Frame: map frame of the course drawing (origin bottom-left, x from the destination')
    w('# towards START, y up).  Seen from START looking at the destination, A and D are on the')
    w('# robot\'s left (small y).')
    w('#')
    w('# Racks are portal frames 0.14 (x) x 0.35 (y) m.  The QR plate is on the face that points')
    w('# towards START (+x).  The robot therefore:')
    w('#   1. drives (Nav2) to the APPROACH pose, on the START side, facing -x;')
    w('#   2. centres on the QR plate (visual servo), then drives under the rack (DOCK_RACK);')
    w('#   3. lifts, drives (Nav2) to the STAGING pose in front of its drop slot;')
    w('#   4. drives into the slot (DOCK_SLOT), lowers the lift, backs out (EXIT_SLOT).')
    w('# The rack_*_cx/cy centres below are only a fallback for docking when the QR geometry is')
    w('# not available; with a readable QR the measured plate position is used instead.')
    w('game_manager:')
    w('  ros__parameters:')
    w('    use_nav2: true')
    w('    # set_initial_pose: publish /initialpose when START is scanned (AMCL).')
    w('    set_initial_pose: false')
    w('    dry_run_travel_time: 3.0')
    w('')
    w('    mission_timeout: 180.0')
    w('    rack_scan_timeout: 15.0')
    w('    end_scan_timeout: 20.0')
    w('    lift_time: 1.5')
    w('    # /lift_cmd is fire-and-forget; lift_bridge echoes on /lift_state.  No echo')
    w('    # within lift_ack_timeout means the bridge/servo link is dead -> abort.')
    w('    require_lift_ack: true       # false = bench test without lift_bridge')
    w('    lift_ack_timeout: 1.0')
    w('    lift_retries: 2')
    w('    # Nav2 refusals to ride out per leg before dropping that rack.')
    w('    nav_retries: 2')
    w(f'    rack_order: "{",".join(ORDER)}"')
    w('    require_end_qr: true')
    w('    end_qr_stops_mission: false')
    w('    strict_rack_match: true')
    w('    rack_qr_cache_time: 30.0')
    w('')
    w('    start_x: 2.72')
    w('    start_y: 1.00')
    w('    start_yaw: 3.1416')
    w('    destination_x: 0.40')
    w('    destination_y: 1.00')
    w('    destination_yaw: 3.1416')
    w('')
    w('    # ---- docking (new) -------------------------------------------------------')
    w('    use_docking: true            # false = old behaviour: lift at the approach pose')
    w('    rack_front_yaw: 0.0          # direction the QR face points to (0 = +x, towards START)')
    w(f'    plate_to_center: {fmt(PLATE_TO_CENTER)}       # QR plate -> rack centre [m]')
    w(f'    qr_offset_y: {fmt(QR_OFFSET_Y)}           # code clipped off-centre along the face [m]')
    for _k in ORDER:
        w(f'    rack_{_k.lower()}_qr_offset_y: {fmt(QR_OFFSET_PER_RACK.get(_k, 0.0))}'
          f'   # per-rack override (0 = global)')
    w(f'    camera_forward: {fmt(CAMERA_FORWARD)}         # camera x on base_link [m] (robot_bringup camera_x)')
    w(f'    camera_pitch: {fmt(CAMERA_PITCH)}           # camera tilt up [rad] (shim it; qr_node --pitch-up)')
    w('    dock_backoff_time: 0.60        # 0.05 m of reverse: the A lane is only that wide')
    w(f'    stop_range: {fmt(STOP_RANGE)}             # servo stops with the plate this far ahead of the camera [m]')
    w('    lift_offset: 0.0             # lift centre ahead of base_link centre [m]')
    w(f'    stage_distance: {fmt(STAGE_DISTANCE)}         # staging pose is this far behind the drop pose [m]')
    w('    dock_timeout: 25.0           # give up a rack / slot docking after this many seconds')
    w('    servo_acquire_timeout: 2.5   # no QR geometry for this long -> dock on the nominal centre')
    w('    v_servo: 0.08                # m/s while centring on the QR plate')
    w('    v_line: 0.10                 # m/s while driving into / out of a rack')
    w('    v_exit: 0.12                 # m/s while backing out of a slot')
    w('    dry_run_dock_time: 1.5')
    w('    end_scan_spin_w: 0.0         # rad/s: turn in place while waiting for END (0 = off)')
    w('    end_scan_standoff: 0.50      # m: park this far past the END plate before reading it')
    w('    end_scan_use_pose: true      # true = go to the fixed END stand-off, not the last drop slot')
    w('    # The START / END plates are standing posts, not paint: every route has to')
    w('    # plan around them, or the robot drives through them on the way to a rack.')
    w('    start_qr_x: 2.4600')
    w('    start_qr_y: 1.3600')
    w('    end_qr_x: 0.7600')
    w('    end_qr_y: 1.6600')
    w('    # Fixed stand-off that faces the END plate once the last rack is down.')
    w('    end_pad_x: 1.1600')
    w('    end_pad_y: 1.6600')
    w('    end_pad_yaw: 3.1416')
    w('    rack_scan_strafe: 0.16       # m: lateral sweep when the front plate is out of view')
    w('    rack_scan_sweep_w: 0.0       # rad/s: sweep +-0.5 rad if the QR is not in view (0 = off)')
    w('    rack_scan_sweep_delay: 1.0   # s without the QR before the sweep starts')
    w('    rack_scan_sweep_period: 1.5  # s per sweep leg')
    w('    rear_dock_enabled: true      # front plate unreadable -> rear pad, spin 180, read the back plate')
    w('    spin_w: 0.9                  # rad/s for SPIN_REAR / SPIN_BACK / SPIN_END')
    w('    spin_tol: 0.05               # rad: stop a spin this close to the target heading')
    w('')
    w('    # One drop pose per delivery (robot centre = rack centre), in delivery order.')
    pts = '; '.join(f'{s["drop"][0]:.3f},{s["drop"][1]:.3f},{s["drop"][2]:.4f}' for s in d['slots'])
    w(f'    destination_points: "{pts}"')
    w('')
    w('    # Nominal rack centres (fallback for docking) and Nav2 approach poses.')
    for k in ORDER:
        cx, cy = centres[k]
        x, y, yaw = d['approach'][k]
        low = k.lower()
        w(f'    rack_{low}_cx: {fmt(cx)}')
        w(f'    rack_{low}_cy: {fmt(cy)}')
        w(f'    rack_{low}_x: {fmt(x)}')
        w(f'    rack_{low}_y: {fmt(y)}')
        w(f'    rack_{low}_yaw: {fmt(yaw)}')
        pad = d['rear'].get(k)
        if pad is not None:
            w(f'    # rear dock: pad behind the rack where the 180 deg spin is clear')
            w(f'    rack_{low}_rear_x: {fmt(pad[0])}')
            w(f'    rack_{low}_rear_y: {fmt(pad[1])}')
            w(f'    rack_{low}_rear_yaw: {fmt(pad[2])}')
    with open(path, 'w', newline='\n') as f:      # LF on every OS: the repo stores yaml as LF
        f.write('\n'.join(lines) + '\n')


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    default_out = os.path.join(here, '..', 'src', 'game_manager', 'config', 'game_params.yaml')
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=default_out)
    ap.add_argument('--check', action='store_true', help='print the clearance table only')
    ap.add_argument('--centres', help='A:x,y;B:x,y;C:x,y;D:x,y (metres) overriding RACK_CENTRES')
    args = ap.parse_args()
    centres = dict(RACK_CENTRES)
    if args.centres:
        for item in args.centres.split(';'):
            k, v = item.split(':')
            centres[k.strip().upper()] = tuple(float(t) for t in v.split(','))
    d = derive(centres)
    ok = check(centres, d)
    if not args.check:
        write_yaml(args.out, centres, d)
        print(f'\nwrote {os.path.normpath(args.out)}')
    if not ok:
        print('\nWARNING: some poses collide - adjust APPROACH_RANGE / APPROACH_DY / SLOTS in this script')
        return 1
    print('\nlayout OK')
    return 0


if __name__ == '__main__':
    sys.exit(main())
