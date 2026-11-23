"""Scenario tests: the patched game_manager (real code) on the fake field.

    cd pi_stack && python3 tests/test_game_manager_sim.py [-v]

No ROS needed.  See sim_harness.py for what is faked.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H  # noqa: E402

PARAMS = os.path.join(H.GM_SRC, 'config', 'game_params.yaml')
LOADER = lambda: H.load_node_module(None, H.GM_SRC)  # noqa: E731

# TRUE rack centres, measured on the course drawing (see docs/FIX_NOTES.md section 6) --
# what the real field looks like.  Keep in sync with tools/make_game_params.py.
TRUE = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
                'C': (1.314, 1.695), 'D': (1.922, 0.368)}

# The ORIGINAL repo's configuration (150x140 racks, approached from the side).
OLD_CENTRES = {'A': (1.275, 1.580), 'B': (1.825, 0.510),
                'C': (1.325, 0.200), 'D': (1.925, 1.720)}
OLD_APPROACH = {'A': (1.275, 1.230, math.pi / 2), 'B': (1.825, 0.860, -math.pi / 2),
                'C': (1.925, 1.370, math.pi / 2), 'D': (1.325, 0.550, -math.pi / 2)}


def with_params(**over):
    p = H.load_params(PARAMS)
    p.update(over)
    return p


def shifted(truth, dx, dy):
    """Configuration that is wrong by (dx, dy) (alternating sign per rack)."""
    out = {}
    for i, (k, (x, y)) in enumerate(truth.items()):
        s = 1 if i % 2 == 0 else -1
        out[k] = (x + s * dx, y - s * dy)
    return out


def apply_centres(p, centres):
    """Put rack centres (and the approach poses derived from them) into the params."""
    for k, (cx, cy) in centres.items():
        low = k.lower()
        p[f'rack_{low}_cx'], p[f'rack_{low}_cy'] = cx, cy
        # the approach pose follows the same recipe as tools/make_game_params.py
        old = (p[f'rack_{low}_x'], p[f'rack_{low}_y'])
        base = H.load_params(PARAMS)
        p[f'rack_{low}_x'] = base[f'rack_{low}_x'] + (cx - base[f'rack_{low}_cx'])
        p[f'rack_{low}_y'] = base[f'rack_{low}_y'] + (cy - base[f'rack_{low}_cy'])
    return p


def report(title, world, gm, expect_n=None, expect_collisions=0):
    inside = world.racks_in_zone()
    cols = sum(world.collisions.values())
    ok = True
    if expect_n is not None:
        ok &= len(inside) >= expect_n
    if expect_collisions is not None:
        ok &= cols <= expect_collisions
    print(f'--> {title}: racks in destination zone {inside}, collisions {world.collisions}, '
          f'missed grabs {world.missed_grabs}, game time {world.t:5.1f}s  '
          f'{"PASS" if ok else "FAIL"}')
    return ok, inside


def main():
    verbose = '-v' in sys.argv
    results = []

    print('\n=== 1) corrected config, true positions = config, QR geometry available')
    w, gm = H.run_game(LOADER, with_params(), TRUE, seed=1, verbose=verbose)
    results.append(report('nominal', w, gm, expect_n=4)[0])
    order = [t for _, t in w.scanned if t.startswith('RACK')]
    seen = []
    for t in order:
        if t[4] not in seen:
            seen.append(t[4])
    print('    rack QR first-read order:', seen)

    print('\n=== 2) config wrong by ~8 cm in x and y: the QR must pull the robot in line')
    p = apply_centres(with_params(), shifted(TRUE, 0.08, 0.08))
    w, gm = H.run_game(LOADER, p, TRUE, seed=2, verbose=verbose)
    results.append(report('config off by 8 cm', w, gm, expect_n=4)[0])

    print('\n=== 3) no QR geometry (only the text): docking on the nominal centres')
    w, gm = H.run_game(LOADER, with_params(), TRUE, seed=3, qr_geometry=False, verbose=verbose)
    results.append(report('nominal docking', w, gm, expect_n=4)[0])

    print('\n=== 4) oversized chassis (0.28 m wide): the docking lane must still be accepted')
    # The real car is 0.194 m wide and the legs leave 0.31 m between their inner faces,
    # i.e. 58 mm each side; 0.14 here is a 3 cm-too-wide car.  Collisions on the transit
    # legs are not asserted: the fake Nav2 flies straight at every goal with no path
    # planning, so a fat chassis cuts corners that a real planner would go around.  What
    # matters is that Nav2 still accepts all four approach poses and the lift still grabs.
    w, gm = H.run_game(LOADER, with_params(), TRUE, seed=4, chassis_hy=0.14, verbose=verbose)
    results.append(report('oversized chassis', w, gm, expect_n=4, expect_collisions=None)[0])

    print('\n=== 5) Nav2 rejects the first goal (retry logic)')
    w, gm = H.run_game(LOADER, with_params(), TRUE, seed=5, nav_fail_first=True, verbose=verbose)
    results.append(report('nav fail once', w, gm, expect_n=4)[0])

    print('\n=== 6) the ORIGINAL configuration (150x140 racks, side approach, C/D swapped),')
    print('       docking off = the original behaviour, on the field as measured here')
    p = with_params(use_docking=False)
    for k, (x, y, yaw) in OLD_APPROACH.items():
        low = k.lower()
        p[f'rack_{low}_x'], p[f'rack_{low}_y'], p[f'rack_{low}_yaw'] = x, y, yaw
    p['destination_points'] = '0.40,0.45,3.1416; 0.40,0.85,3.1416; 0.40,1.25,3.1416; 0.40,1.62,3.1416'
    w, gm = H.run_game(LOADER, p, TRUE, seed=6, verbose=verbose)
    inside, cols = w.racks_in_zone(), sum(w.collisions.values())
    print(f'--> original config: racks in destination zone {inside}, collisions {w.collisions}, '
          f'scanned QR codes {sorted({t for _, t in w.scanned if t.startswith("RACK")})}')
    results.append(len(inside) == 0)          # expected to FAIL to deliver - that is the point

    print('\n=== 7) corrected positions but C and D hints swapped: must skip, never lift the wrong rack')
    swapped = dict(TRUE)
    swapped['C'], swapped['D'] = TRUE['D'], TRUE['C']
    p = apply_centres(with_params(), swapped)
    w, gm = H.run_game(LOADER, p, TRUE, seed=7, verbose=verbose)
    # The fake Nav2 flies straight at the goal with no obstacle avoidance, so asking for
    # C's place while D stands there drags the chassis through B's legs.  That path is a
    # property of the harness, not of the node: what must hold is "two racks delivered,
    # the wrong rack never lifted".
    ok, inside = report('swapped C/D', w, gm, expect_n=2, expect_collisions=None)
    # Which two racks get out depends on where the wrong hint sends the robot (it may go
    # round the back of the rack that is really there); what must hold is: two deliveries,
    # and never a lift of a rack whose plate says another letter -- the logs above show the
    # "at rack D but scanned C; ignoring it" refusals.
    results.append(ok and len(inside) >= 2)

    print('\n=== 8) rear dock: the front plate of C is unreadable, the robot must go round')
    # Both faces of a rack carry the same plate.  With the front one blind the node has to
    # drive to the pad behind C, spin 180 deg there and dock from the back - the only
    # rotation allowed anywhere in the mission.
    p = with_params(rack_scan_timeout=6.0, rack_qr_cache_time=0.0)
    w, gm = H.run_game(LOADER, p, TRUE, seed=8, verbose=verbose,
                       blind={('C', 'front')})
    ok, inside = report('rear dock C', w, gm, expect_n=4)
    print(f'    sanctioned spin ticks {w.spins}, illegal turns {w.turns}, '
          f'spin sweeps {sorted(w.spin_sweeps)}')
    results.append(ok and w.spins > 0 and w.turns == 0 and not w.spin_sweeps)

    print('\nSUMMARY: %d/%d scenarios as expected' % (sum(results), len(results)))
    print('Game manager simulation test', 'PASSED' if all(results) else 'FINISHED WITH ISSUES')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
