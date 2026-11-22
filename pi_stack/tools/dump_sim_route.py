"""Dump every leg the simulator would drive, as JSON, for the real robot to replay.

    python3 pi_stack/tools/dump_sim_route.py --order A,B,C,D --out routes/abcd.json

The bench then passes ``route_script:=<file>`` and the node follows these exact
waypoints instead of planning its own - that is the only way the real path can
be identical to the recorded simulation.
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, HERE)

import sim_harness as H          # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--order', default='A,B,C,D')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', default='route.json')
    args = ap.parse_args()

    node = os.path.join('src', 'game_manager', 'game_manager', 'game_manager_node.py')
    pkg = os.path.abspath(os.path.join(ROOT, 'src', 'game_manager'))

    def loader():
        return H.load_node_module(node, package_dir=pkg)

    params = H.load_params(os.path.join(ROOT, 'src', 'game_manager', 'config',
                                       'game_params.yaml'))
    params['rack_order'] = args.order
    H.ROUTE_LOG.clear()
    racks = {'A': (1.119, 1.481), 'B': (1.817, 0.634),
                'C': (1.314, 0.305), 'D': (1.922, 1.632)}
    world, gm = H.run_game(loader, params, racks, seed=args.seed)
    legs = list(H.ROUTE_LOG)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w', encoding='utf-8') as fh:
        json.dump({'order': args.order, 'legs': legs}, fh, indent=1)
    dist = sum(sum(((l['route'][i + 1][0] - l['route'][i][0]) ** 2 +
                    (l['route'][i + 1][1] - l['route'][i][1]) ** 2) ** 0.5
                   for i in range(len(l['route']) - 1)) for l in legs)
    print('%d legs, %.2f m, finished at %.1f s -> %s'
          % (len(legs), dist, world.t, args.out))


if __name__ == '__main__':
    main()
