#!/bin/bash
# Confirm the values that matter are actually on the Pi.
PA=~/7503_GroupProject/pi_stack/src/game_manager/config/game_params.yaml
GM=~/7503_GroupProject/pi_stack/src/game_manager/game_manager/game_manager_node.py
echo "== pads and the D detour =="
grep -nE 'rack_[abcd]_x:|rack_[abcd]_y:|rack_d_via' "$PA"
echo "== quiet-wait docking =="
grep -nE 'rack_hold|rack_turn_|rack_qr_far|rack_scan_strafe|rear_dock_enabled|rack_scan_timeout' "$PA"
echo "== node probes =="
for pat in 'rack_hold' 'rack_turn_step' '_turn_offsets' 'hold_until' 'never drives round the back' 'turn_settle' 'C->D' '_rack_via2_pending' 'rack_.key._via2_x'; do
  printf '%-28s %s\n' "$pat" "$(grep -c -- "$pat" "$GM")"
done
echo "== two trees identical? =="
md5sum "$PA" ~/lidar_ros_ws/src/game_manager/config/game_params.yaml
