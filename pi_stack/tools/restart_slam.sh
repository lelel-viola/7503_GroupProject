#!/bin/bash
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

pkill -9 -f 'async_slam_toolbox_node' 2>/dev/null
sleep 3
setsid nohup ros2 run slam_toolbox async_slam_toolbox_node \
    --ros-args --params-file "$HOME/maps/slam_wild.yaml" \
    > /tmp/map_slam.log 2>&1 < /dev/null &
sleep 10
ros2 lifecycle set /slam_toolbox configure 2>&1 | tail -n 1
sleep 4
ros2 lifecycle set /slam_toolbox activate 2>&1 | tail -n 1
sleep 20
echo "== after 20 s =="
pgrep -af 'async_slam_toolbox_node' | cut -c1-90
ros2 lifecycle get /slam_toolbox 2>&1
timeout 6 ros2 topic echo /map --once --field info 2>&1 | grep -E 'width|height'
tail -n 4 /tmp/map_slam.log
