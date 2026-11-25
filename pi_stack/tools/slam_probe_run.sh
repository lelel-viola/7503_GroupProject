#!/usr/bin/env bash
# Restart the mapping stack, snapshot the map, drive one metre backwards along
# the corridor the robot just came from, snapshot again.
# A map of a still robot proves nothing; a drive of a known length shows whether
# the walls stay single.  Backwards, so the ground is known clear.

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

pkill -9 -f 'async_slam_toolbox_[n]ode' 2>/dev/null
pkill -9 -f 'tools/[s]can_fix' 2>/dev/null
sleep 2

python3 tools/write_slam_yaml.py

setsid nohup python3 -u tools/scan_fix.py >/tmp/scan_fix.log 2>&1 </dev/null &
sleep 2
setsid nohup ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
    --params-file "$HOME/maps/slam_wild.yaml" >/tmp/slam.log 2>&1 </dev/null &
sleep 6

ros2 lifecycle set /slam_toolbox configure >/dev/null 2>&1
ros2 lifecycle set /slam_toolbox activate >/dev/null 2>&1
sleep 3
echo "slam: $(ros2 lifecycle get /slam_toolbox 2>&1)"
if ! grep -q "Registering sensor" /tmp/slam.log 2>/dev/null; then
    echo "-- slam log --"
    tail -n 8 /tmp/slam.log
fi

echo "-- map A (robot still) --"
python3 -u tools/save_map.py --out "$HOME/maps/probe_a" 2>&1 | tail -1

echo "-- drive 1 m backwards --"
timeout 120 python3 -u tools/drive_dist.py --dist 1.000 --speed 0.15 --sign -1 2>&1 | tail -3
sleep 4

echo "-- map B (after the drive) --"
python3 -u tools/save_map.py --out "$HOME/maps/probe_b" 2>&1 | tail -1
echo "done"
