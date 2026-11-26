#!/bin/bash
# Deploy the game_manager node + params from /tmp to both trees, keeping inodes.
set -e
TS=$(date +%H%M%S)
GM=~/7503_GroupProject/pi_stack/src/game_manager/game_manager/game_manager_node.py
PA=~/7503_GroupProject/pi_stack/src/game_manager/config/game_params.yaml
GM2=~/lidar_ros_ws/src/game_manager/game_manager/game_manager_node.py
PA2=~/lidar_ros_ws/src/game_manager/config/game_params.yaml

cp -p "$GM" "$GM.bak_$TS"
cp -p "$PA" "$PA.bak_$TS"

cp /tmp/gm_new.py "$GM"
cp /tmp/params_new.yaml "$PA"

# the second tree is a separate file unless it is the same inode; mirror it
if [ "$(readlink -f "$GM")" != "$(readlink -f "$GM2")" ]; then
  cp -p "$GM2" "$GM2.bak_$TS"
  cp /tmp/gm_new.py "$GM2"
fi
if [ "$(readlink -f "$PA")" != "$(readlink -f "$PA2")" ]; then
  cp -p "$PA2" "$PA2.bak_$TS"
  cp /tmp/params_new.yaml "$PA2"
fi

python3 - "$GM" <<'PY'
import ast, io, sys
s = io.open(sys.argv[1], encoding='utf-8').read()
ast.parse(s)
print('PI AST OK', len(s), 'bytes', s.count('\n') + 1, 'lines')
PY

echo "--- md5 ---"
md5sum "$GM" "$GM2" "$PA" "$PA2" ~/lidar_ros_ws/build/game_manager/config/game_params.yaml
echo "--- inodes ---"
ls -li "$GM" "$GM2"
echo "--- probes ---"
echo "staging at        $(grep -c 'staging at' "$GM")"
echo "_post_safe_y      $(grep -c '_post_safe_y' "$GM")"
echo "lane_y = ty       $(grep -c 'lane_y = ty' "$GM")"
echo "via decl          $(grep -c '_via_x., 0.0' "$GM")"
echo "--- params ---"
grep -n 'stop_range\|camera_pitch\|rack_a_via_x\|rack_a_via_y\|rack_a_x\|rack_d_x\|post_clearance\|mission_timeout:\|end_scan_timeout\|narrow_lane' "$PA"
echo "--- import ---"
cd ~/7503_GroupProject/pi_stack/src/game_manager
python3 -c 'from game_manager.game_manager_node import GameManager; print("import OK", len([n for n in dir(GameManager) if not n.startswith("__")]), "attrs")' 2>&1 | tail -3
