#!/usr/bin/env bash
# One-shot launcher for the Raspberry Pi: sources the three workspaces and
# starts the camera, QR scanner and lidar.
#
#   ~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_robot.sh
#   ros2 launch robot_bringup robot_bringup.launch.py   # equivalent

set -euo pipefail

# ROS_DOMAIN_ID must match the chassis firmware: chassis_firmware/sdkconfig has
# CONFIG_MICRO_ROS_DOMAIN_ID=20. The Pi's shell defaults to 0, so without this
# the agent connects but the board's /odom and the Pi's /scan live in two
# different DDS domains - `ros2 node list` looks empty and Nav2 gets no odom.
# Override for a one-off run with `ROS_DOMAIN_ID=0 start_match.sh`.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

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
