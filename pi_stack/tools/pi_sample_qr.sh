#!/usr/bin/env bash
# Sample /qr_detected for N seconds and print the geometry it reports.
#   sample_qr.sh [seconds]
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

SECS="${1:-20}"
echo "sampling /qr_detected for ${SECS}s ..."
timeout "$SECS" ros2 topic echo /qr_detected 2>/dev/null \
  | grep -oE '"text": *"[^"]*"|"fwd": *[-0-9.]+|"left": *[-0-9.]+|"bearing": *[-0-9.]+' \
  | paste - - - - 2>/dev/null | tail -12
echo "== done"
