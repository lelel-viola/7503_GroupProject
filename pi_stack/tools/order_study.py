#!/usr/bin/env python3
"""Sweep the 24 pick orders through the fake-ROS simulation and print a scoreboard.

The state machine takes `rack_order` as a parameter, so the visiting order is a free
choice.  It is not obvious which one is fastest: the drop zone sits at x = 0.2-0.55, so
every delivery ends with a long drive back into the field, and the first approach starts
from START at (2.72, 1.00).  Rather than guess, run all 24.

  python tools/order_study.py                 # 1 seed each, quick look
  python tools/order_study.py --seeds 5       # 5 seeds each, the numbers we quote

Nothing here needs ROS.
"""
import argparse
import copy
import itertools
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PI_STACK = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(PI_STACK, 'tests'))

import sim_harness as H                                        # noqa: E402
from make_game_params import RACK_CENTRES, ORDER               # noqa: E402

PARAMS = os.path.join(PI_STACK, 'src', 'game_manager', 'config', 'game_params.yaml')
NODE = os.path.join(PI_STACK, 'src', 'game_manager', 'game_manager', 'game_manager_node.py')
PKG = os.path.join(PI_STACK, 'src', 'game_manager')


def run(order, seed=1):
    params = copy.deepcopy(BASE)
    params['rack_order'] = ','.join(order)
    world, _ = H.run_game(LOAD_NODE, params, RACK_CENTRES, seed=seed)
    return world


def score(world):
    """5 points per rack in the destination zone, -2 per wall hit (course rules)."""
    return 5 * len(world.racks_in_zone()) - 2 * world.collisions['wall']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=1)
    args = ap.parse_args()

    rows = []
    for perm in itertools.permutations('ABCD'):
        worlds = [run(perm, seed) for seed in range(1, args.seeds + 1)]
        delivered = [len(w.racks_in_zone()) for w in worlds]
        times = [w.t for w in worlds]
        cols = [w.collisions['rack'] for w in worlds]
        rows.append({
            'order': ''.join(perm),
            'delivered': min(delivered),
            'time': statistics.mean(times),
            'worst': max(times),
            'rack_hits': max(cols),
            'score': min(score(w) for w in worlds),
        })

    rows.sort(key=lambda r: (-r['delivered'], -r['score'], r['time']))
    print(f"\n{'order':7s} {'delivered':>9s} {'mean t':>8s} {'worst t':>8s} "
          f"{'rack hits':>9s} {'score':>6s}")
    for r in rows:
        flag = '' if r['time'] <= 180.0 and r['rack_hits'] == 0 else \
               '  <-- over 180 s' if r['time'] > 180.0 else '  <-- grazes a rack'
        mark = '  * current' if r['order'] == ''.join(ORDER) else ''
        print(f"{r['order']:7s} {r['delivered']:9d} {r['time']:8.1f} {r['worst']:8.1f} "
              f"{r['rack_hits']:9d} {r['score']:6d}{flag}{mark}")

    best = rows[0]
    cur = next(r for r in rows if r['order'] == ''.join(ORDER))
    print(f"\ncurrent order {'->'.join(ORDER)}: mean {cur['time']:.1f} s, "
          f"score {cur['score']}")
    print(f"best order {best['order']}: mean {best['time']:.1f} s, score {best['score']}"
          f"  (saves {cur['time'] - best['time']:.1f} s)")
    if best['order'] != ''.join(ORDER):
        print(f"\n-> change ORDER in tools/make_game_params.py to "
              f"{list(best['order'])!r} and regenerate game_params.yaml")
    return 0


BASE = H.load_params(PARAMS)
LOAD_NODE = lambda: H.load_node_module(NODE, PKG)              # noqa: E731

if __name__ == '__main__':
    sys.exit(main())
