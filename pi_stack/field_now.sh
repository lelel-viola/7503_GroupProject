#!/bin/bash
# Full mission, map anchored on the pad, no lidar in the localisation chain.
#
# Why no lidar_pose any more (2026-11-26, measured on the pad):
#   the solver locks onto a pair of edges 2.00 m apart that sit 0.44 m off the
#   real barriers (measured 1.00 m from the chassis centre to the south barrier
#   with a tape, while the fit called it 0.56 m).  A systematic 0.4 m lateral
#   bias is worse than no correction at all: map->odom starts on the pad anchor
#   by definition, and every rack QR re-anchor trims the rest.
#   The lidar still runs the obstacle watchdog; it just does not write the TF.
set -x
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"

pkill -9 -f 'mission_supervisor' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
pkill -9 -f 'tools/lidar_pose.py' 2>/dev/null
pkill -9 -f 'remote_field.sh' 2>/dev/null
sleep 2

cd "$HOME/7503_GroupProject/pi_stack" || exit 1
setsid nohup bash ./remote_field.sh > /tmp/field_run.log 2>&1 &
sleep 14

echo "== the stack =="
tail -n 6 /tmp/field_run.log

echo "== map->odom must come from the pad anchor (static), not the lidar =="
timeout 6 ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -m1 -A1 Translation | tr -d '\n'
echo
pgrep -af 'tools/lidar_pose.py' | head -n 2
echo "(no line above = no lidar writer, which is what we want)"

echo "== the game manager keeps its own QR re-anchor =="
timeout 10 ros2 param set /game_manager pose_reanchor true 2>&1 | tail -n 2

echo "== the parameters the running game manager really has =="
for p in stop_range rack_a_x rack_a_via_x rack_a_via_y mission_timeout \
         end_scan_timeout post_clearance narrow_lane_racks; do
    printf '  %-18s ' "$p"
    timeout 6 ros2 param get /game_manager "$p" 2>&1 | tail -n 1
done

echo "== 12 s later =="
sleep 12
curl -s -m 6 http://127.0.0.1:8097/telemetry.json |
    python3 -c "import sys,json;d=json.load(sys.stdin);print('mission',d.get('mission'));print('odom',d.get('odom'));print('qr',d.get('qr'));print('rates',d.get('rates'))"
echo "== watch it with: tail -f /tmp/field_run.log =="
