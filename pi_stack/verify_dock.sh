#!/bin/bash
# After deploy_pi.sh: prove the new knob is live and print it.
set -u
GM=$HOME/7503_GroupProject/pi_stack/src/game_manager/game_manager/game_manager_node.py
PA=$HOME/7503_GroupProject/pi_stack/src/game_manager/config/game_params.yaml
echo "--- node probes ---"
echo "rack_dock_timeout decl  $(grep -c "declare_parameter('rack_dock_timeout'" "$GM")"
echo "rack_dock_timeout use   $(grep -c 'self._rack_dock_timeout\|rack_dock_timeout.' "$GM")"
echo "ran out of time         $(grep -c 'ran out of time' "$GM")"
echo "enter_odom              $(grep -c 'enter_odom' "$GM")"
echo "--- yaml ---"
grep -nE 'dock_timeout|rack_hold|rack_qr_far|camera_pitch:|stop_range|rack_a_x|rack_d_x' "$PA"
python3 - "$PA" <<'PY'
import sys, yaml
p = yaml.safe_load(open(sys.argv[1], encoding='utf-8'))['game_manager']['ros__parameters']
for k in ('dock_timeout', 'rack_dock_timeout', 'rack_hold', 'rack_qr_far',
          'stop_range', 'camera_pitch', 'rack_a_x', 'rack_d_x'):
    print('  %-18s %s' % (k, p.get(k, '<missing>')))
print('  parameters        %d' % len(p))
PY
