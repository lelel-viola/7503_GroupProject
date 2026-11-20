#!/usr/bin/env bash
# Hard teardown for every process the match stack can start.
# Written as a file (not a one-liner) because `pkill -f` matches the ssh
# command line itself whenever the pattern appears in it.
set +e

pkill -9 -f 'start_matc[h]\.sh'
pkill -9 -f 'ros2 launch game_manage[r]'
pkill -9 -f 'ros2 launch robot_bringu[p]'
pkill -9 -f 'ros2 launch robot_navigatio[n]'
pkill -9 -f '/opt/ros/jazzy/lib/nav2_'
pkill -9 -f '/opt/ros/jazzy/lib/opennav_'
pkill -9 -f '/opt/ros/jazzy/lib/robot_state_publishe[r]'
pkill -9 -f '/opt/ros/jazzy/lib/rviz2'
pkill -9 -f 'lidar_ros_ws/instal[l]'
pkill -9 -f 'camera_ws/install[3]'
pkill -9 -f 'dase7503/mission_superviso[r]'
pkill -9 -f 'oradar_sca[n]'
pkill -9 -f 'micro-ros-agen[t]'
sleep 2

left=$(pgrep -c -f '/opt/ros/jazzy/lib/nav2_|lidar_ros_ws/instal[l]|mission_superviso[r]' 2>/dev/null)
echo "remaining stack processes: ${left:-0}"
