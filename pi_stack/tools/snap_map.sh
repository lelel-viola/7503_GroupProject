#!/bin/bash
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1
timeout 40 python3 -u tools/save_map.py --out "$HOME/maps/$1"
