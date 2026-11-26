#!/bin/bash
# Start the mission stack WITHOUT touching the sensors or the solver.
# The solver is already up and owns map->odom (preflight passed on it),
# so we only launch the game manager and the supervisor.
set -x
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

# nothing stale may drive
pkill -9 -f 'mission_supervisor' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
sleep 2

if pgrep -f 'tools/lidar_pose.py' > /dev/null; then
    echo "solver: running (keeping it)"
else
    echo "solver: NOT running -- aborting, run field_now_lidar.sh instead"
    exit 1
fi

setsid nohup ros2 launch game_manager game_manager.launch.py use_nav2:=false use_docking:=true \
    direct_drive:=true direct_speed:=0.26 mission_timeout:=600.0 > /tmp/tb_gm.log 2>&1 &
sleep 14
timeout 10 ros2 param set /game_manager pose_reanchor true 2>&1 | tail -n 1
sleep 4

echo "== manager view =="
curl -s -m 6 http://127.0.0.1:8097/telemetry.json |
    python3 -c "import sys,json;d=json.load(sys.stdin);print('odom',d.get('odom'));print('mission',d.get('mission'));print('qr',d.get('qr'))"

echo "== manager log so far =="
tail -n 12 /tmp/tb_gm.log

setsid nohup python3 tools/mission_supervisor.py --geometry --timeout 900 \
    > /tmp/tb_sup.log 2>&1 &
sleep 4
echo "== supervisor =="
tail -n 6 /tmp/tb_sup.log
