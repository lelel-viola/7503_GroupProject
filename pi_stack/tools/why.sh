#!/bin/bash
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

echo "== is there an imu anywhere =="
timeout 6 ros2 topic list 2>&1 | grep -i -E 'imu|gyro|accel' || echo "no imu topic"
timeout 6 ros2 node list 2>&1 | grep -i -E 'imu|odom|fusion' || echo "no imu node"

echo
echo "== what feeds the map =="
ros2 param get /slam_toolbox scan_topic 2>&1
ros2 param get /slam_toolbox use_scan_matching 2>&1
ros2 param get /slam_toolbox minimum_travel_distance 2>&1
ros2 param get /slam_toolbox minimum_travel_heading 2>&1

echo
echo "== scan statistics =="
timeout 40 python3 -u tools/scan_stats.py
