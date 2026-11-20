#!/usr/bin/env bash
# Launch the full mission with a command line that never contains the script name
# (pi_teardown.sh and this launcher both pkill on that pattern).
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/lidar_ros_ws/install/setup.bash" ] && source "$HOME/lidar_ros_ws/install/setup.bash"
[ -f "$HOME/camera_ws/install3/setup.bash" ] && source "$HOME/camera_ws/install3/setup.bash"
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
cd "$HOME/7503_GroupProject"
exec bash pi_stack/src/robot_bringup/scripts/start_match.sh "$@"
