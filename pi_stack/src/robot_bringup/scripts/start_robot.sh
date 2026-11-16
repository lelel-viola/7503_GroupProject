#!/usr/bin/env bash
# One-shot launcher for the Raspberry Pi: sources the three workspaces and
# starts the camera, QR scanner and lidar.
#
#   ~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_robot.sh
#   ros2 launch robot_bringup robot_bringup.launch.py   # equivalent

set -euo pipefail

set +u
source /opt/ros/jazzy/setup.bash
# Workspaces live under $HOME: do not hardcode the account name, and say so
# loudly when one is missing - a silent `source` failure means no lidar and
# no camera, which looks like a Nav2 bug instead of a setup problem.
for ws in "$HOME/lidar_ros_ws/install/setup.bash" \
          "$HOME/camera_ws/install3/setup.bash"; do
    if [ -f "$ws" ]; then
        source "$ws"
    else
        echo "warning: $ws not found; lidar/camera will not come up" >&2
    fi
done
set -u

exec ros2 launch robot_bringup robot_bringup.launch.py "$@"
