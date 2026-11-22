"""Scenario 1 with a shorter docking back-off, to see whether A can still find its
plate without reversing into D.  A's lane (A x=1.119, D x=1.922) leaves only about
5 cm of reverse room for a 0.229 m chassis.

    cd pi_stack && python tests/_s1_backoff.py [seconds]
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H  # noqa: E402
from test_game_manager_sim import LOADER, TRUE, with_params  # noqa: E402

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 0.6
p = with_params(dock_backoff_time=secs)
world, gm = H.run_game(LOADER, p, TRUE, seed=1, verbose=False)
print('back-off %.2f s (%.2f m)' % (secs, secs * 0.08))
print('delivered :', gm._delivered)
print('in zone   :', sorted(world.racks_in_zone()))
print('time      : %.1f s' % world.t)
print('collisions:', world.collisions)
