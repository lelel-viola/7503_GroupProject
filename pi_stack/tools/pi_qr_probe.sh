#!/usr/bin/env bash
# Record every /qr_detection message for N seconds into a log, so the numbers can
# be read afterwards (the user cannot watch ros2 output while holding a card).
#   qr_probe.sh [seconds] [outfile]
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

SECS="${1:-300}"
OUT="${2:-$HOME/dase7503/qr_probe.log}"
: > "$OUT"
setsid nohup timeout "$SECS" ros2 topic echo /qr_detection >> "$OUT" 2>&1 < /dev/null &
sleep 1
echo "recording /qr_detection for ${SECS}s -> $OUT"
