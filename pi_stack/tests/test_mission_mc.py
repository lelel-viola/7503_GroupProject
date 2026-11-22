#!/usr/bin/env python3
"""Monte-Carlo / failure-injection suite for a whole 3-minute mission.

`test_game_manager_sim.py` checks seven hand-written scenarios.  This file asks the
other question: how often does it still work when the world is not the one the config
was tuned on?  Every group runs the real node in the fake-ROS world and answers one
decision-relevant question:

  1 timing      does the nominal run stay inside the 180 s limit, with how much margin
  2 speed       how slow can the chassis go before the deadline is lost
  3 nav fails   what one / two refused Nav2 goals cost (the node retries once)
  4 no pose     QR text only, no solvePnP pose on /qr_detection (blurred / small code)
  5 dead lift   servo or bridge silent: does the run claim success anyway
  6 placement   racks not where the drawing says: how far off can they be
  7 order       guard on the chosen order (tools/order_study.py picks it)

Scoring follows the course: 5 points per rack in the destination zone, -2 per wall hit.
"""
import copy
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PI_STACK = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import sim_harness as H                                        # noqa: E402

PARAMS = os.path.join(PI_STACK, 'src', 'game_manager', 'config', 'game_params.yaml')
NODE = os.path.join(PI_STACK, 'src', 'game_manager', 'game_manager', 'game_manager_node.py')
PKG = os.path.join(PI_STACK, 'src', 'game_manager')
LIMIT = 180.0

BASE = H.load_params(PARAMS)
LOAD_NODE = lambda: H.load_node_module(NODE, PKG)              # noqa: E731
TRUE = {'A': (1.119, 1.481), 'B': (1.817, 0.634),
                'C': (1.314, 0.305), 'D': (1.922, 1.632)}

RESULTS = []


def run(**kw):
    racks = kw.pop('true_racks', TRUE)
    params = kw.pop('params', None) or BASE
    world, gm = H.run_game(LOAD_NODE, params, racks, **kw)
    return world


def check(name, ok, detail):
    RESULTS.append((name, bool(ok), detail))
    print(f'  {"PASS" if ok else "FAIL"}  {name}: {detail}')


def score(world):
    return 5 * len(world.racks_in_zone()) - 2 * world.collisions['wall']


def group(title):
    print(f'\n=== {title}')


def main():
    # ---------------------------------------------------------------- 1 timing
    group('1) nominal, 8 seeds: does 3 minutes hold')
    times, racks, cuts, turns, swept = [], [], 0, 0, set()
    for seed in range(1, 9):
        w = run(seed=seed)
        times.append(w.t)
        racks.append(len(w.racks_in_zone()))
        cuts += w.route_cuts
        turns += w.turns
        swept |= w.carried_hits
    times_sorted = sorted(times)
    p95 = times_sorted[int(0.95 * (len(times_sorted) - 1))]
    check('all four racks delivered every seed', min(racks) == 4, f'delivered {racks}')
    check('worst run under 180 s', max(times) < LIMIT,
          f'mean {np.mean(times):.1f}s  p95 {p95:.1f}s  max {max(times):.1f}s  '
          f'margin {LIMIT - max(times):.1f}s')
    check('every Nav2 goal got a rack-free route', cuts == 0,
          f'{cuts} goal(s) had to fall back to a straight line over 8 seeds')
    check('the chassis never rotates (mecanum: no turn is ever needed)', turns == 0,
          f'{turns} tick(s) with a non-zero angular command over 8 seeds')
    check('the carried rack never sweeps another rack', not swept,
          f'load touched {sorted(swept) or "nothing"}')

    # ---------------------------------------------------------------- 2 speed
    group('2) chassis slower than nominal 0.22 m/s')
    for scale in (1.0, 0.9, 0.8, 0.7):
        w = run(seed=1, speed_scale=scale)
        check(f'scale {scale:.1f} ({0.22 * scale:.2f} m/s)',
              4 == len(w.racks_in_zone()) and (w.t < LIMIT or scale < 0.75),
              f'{len(w.racks_in_zone())} racks, {w.t:.1f}s, score {score(w)}')

    # ---------------------------------------------------------------- 3 nav fails
    group('3) Nav2 refusing goals (nav_retries=2 -> three attempts per leg)')
    w1 = run(seed=1, nav_fail_n=1)
    check('one refusal is absorbed', len(w1.racks_in_zone()) == 4,
          f'{len(w1.racks_in_zone())} racks, {w1.t:.1f}s')
    w2 = run(seed=1, nav_fail_n=2)
    check('two refusals are absorbed too (used to cost a rack)',
          len(w2.racks_in_zone()) == 4,
          f'{len(w2.racks_in_zone())} racks, {w2.t:.1f}s, score {score(w2)}')
    w3 = run(seed=1, nav_fail_n=3)
    # Three refusals used to cost the first rack; the "0.30 m further out" and
    # "go round the back" fallbacks now absorb them, so a full score is expected.
    check('three refusals are absorbed as well',
          len(w3.racks_in_zone()) == 4 and w3.state == 'DONE' and w3.t < LIMIT,
          f'{len(w3.racks_in_zone())} racks, {w3.t:.1f}s, score {score(w3)}')

    # ---------------------------------------------------------------- 4 no pose
    group('4) QR text only, /qr_detection silent (blurred code, solvePnP dead)')
    w = run(seed=1, qr_geometry=False)
    check('falls back to the nominal centre and still delivers',
          len(w.racks_in_zone()) == 4,
          f'{len(w.racks_in_zone())} racks, {w.t:.1f}s, score {score(w)}')

    # ---------------------------------------------------------------- 5 dead lift
    group('5) lift never moves (servo unplugged / lift_bridge not running)')
    w = run(seed=1, lift_dead=True)
    moved = max(abs(w.racks[k]['x'] - TRUE[k][0]) + abs(w.racks[k]['y'] - TRUE[k][1])
                for k in TRUE)
    check('no rack is delivered', len(w.racks_in_zone()) == 0,
          f'{len(w.racks_in_zone())} racks, state {w.state}, {w.t:.1f}s')
    check('rack stays where it was (nothing dragged)', moved < 1e-9,
          f'largest rack displacement {moved * 1000:.0f} mm')
    check('run terminates instead of hanging', w.state == 'DONE' and w.t < 260.0,
          f'lift_cmd published {w.lift_ignored}x, ended at {w.t:.1f}s')
    check('the abort is reported, not dressed up as a clean run',
          w.done_reason == 'lift not acknowledged',
          f'mission_result = {w.done_reason!r}')
    check('it retried before giving up (3 up attempts + the safety down)',
          w.lift_ignored == 4, f'{w.lift_ignored} lift_cmd messages')
    # The first rack depends on rack_order, so the back-out end point has to be
    # measured against that rack, not against a hard-coded x.  Which way "out"
    # points depends on the face the robot approaches from: A is read from -x
    # (the destination side), every other rack from +x.
    first = str(BASE['rack_order']).split(',')[0].strip().upper()
    out = 1.0 if BASE['rack_%s_x' % first.lower()] > TRUE[first][0] else -1.0
    check('it backs out and never reaches the drop zone',
          out * (w.robot.x - TRUE[first][0]) > 0.10 and len(w.racks_in_zone()) == 0,
          f'robot ended at ({w.robot.x:.2f}, {w.robot.y:.2f}) after failing on rack '
          f'{first} at x {TRUE[first][0]:.2f}; BACK_OUT ran before DONE '
          f'(open loop in the fake world: cmd_vel moves nothing)')

    # ---------------------------------------------------------------- 6 placement
    group('6) racks placed off the drawing (Gaussian per axis)')
    for sigma in (0.03, 0.06, 0.10):
        good, detail = 0, []
        for seed in (1, 2, 3):
            rng = np.random.default_rng(500 + seed + int(sigma * 1000))
            jittered = {k: (v[0] + rng.normal(0, sigma), v[1] + rng.normal(0, sigma))
                        for k, v in TRUE.items()}
            w = run(seed=seed, true_racks=jittered)
            good += len(w.racks_in_zone()) == 4
            detail.append(f'{len(w.racks_in_zone())}@{w.t:.0f}s')
        check(f'sigma {sigma * 1000:.0f} mm: all four delivered', good == 3,
              f'{good}/3 runs, {", ".join(detail)}')

    # ---------------------------------------------------------------- 7 order
    group('7) chosen order on three seeds (tools/order_study.py picks it)')
    ts = []
    for seed in (1, 2, 3):
        w = run(seed=seed)
        ts.append(w.t)
        ok = len(w.racks_in_zone()) == 4
        check(f'seed {seed}: {BASE["rack_order"]}', ok,
              f'{len(w.racks_in_zone())} racks, {w.t:.1f}s, '
              f'collisions {w.collisions}, score {score(w)}')
    check('order guard: mean run under 155 s', np.mean(ts) < 155.0,
          f'mean {np.mean(ts):.1f}s (limit 180 s)')

    bad = [r for r in RESULTS if not r[1]]
    print(f'\nSUMMARY: {len(RESULTS) - len(bad)}/{len(RESULTS)} checks as expected')
    for name, _, detail in bad:
        print(f'  FAILED  {name}: {detail}')
    print('Mission Monte-Carlo suite ' + ('PASSED' if not bad else 'FAILED'))
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main())
