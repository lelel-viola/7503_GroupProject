"""One-scenario check: does the mission still finish once the END plate moves to the
lower-left corner of the destination zone (0.76, 1.66) and the node has to drive to
the explicit stand-off pose first?

    cd pi_stack && python tests/_one_nominal.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H  # noqa: E402

PARAMS = os.path.join(H.GM_SRC, 'config', 'game_params.yaml')
TRUE = {'A': (1.119, 1.481), 'B': (1.817, 0.634),
        'C': (1.314, 0.305), 'D': (1.922, 1.632)}


def main():
    p = H.load_params(PARAMS)
    loader = lambda: H.load_node_module(None, H.GM_SRC)  # noqa: E731
    world, gm = H.run_game(loader, p, TRUE, seed=1, verbose=False)
    inside = world.racks_in_zone()
    print('delivered   :', gm._delivered, 'slots', gm._slots_used)
    print('in zone     :', sorted(inside))
    print('reason      :', getattr(gm, '_finish_reason', None) or gm._state)
    print('time        : %.1f s' % world.t)
    print('collisions  :', world.collisions)
    print('spins/turns :', world.spins, world.turns, 'sweeps', world.spin_sweeps)
    print('state       :', gm._state)
    print('end pad     :', gm._end_pad)
    return 0


if __name__ == '__main__':
    sys.exit(main())
