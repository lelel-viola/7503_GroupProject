#!/usr/bin/env bash
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/lidar_ros_ws/install/setup.bash" ] && source "$HOME/lidar_ros_ws/install/setup.bash"
[ -f "$HOME/camera_ws/install3/setup.bash" ] && source "$HOME/camera_ws/install3/setup.bash"
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
exec python3 "$HOME/7503_GroupProject/pi_stack/tools/live_view.py" --port "${1:-8095}"
