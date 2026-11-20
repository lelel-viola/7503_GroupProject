#!/usr/bin/env bash
# Bring up only the chassis interface (serial_base + sensors), no Nav2, no motion.
#   pi_base_only.sh start|stop|lift|status
#
# lift: send up then down through /lift_cmd and report what /lift_state says --
# this is the servo path the mission uses, and it needs no racks.
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

case "${1:-status}" in
start)
    pkill -f 'robot_bringup.launc[h].py' 2>/dev/null
    sleep 2
    setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
        serial_port:=/dev/esp32 publish_odom_tf:=true \
        > /tmp/bringup.log 2>&1 < /dev/null &
    sleep 12
    echo "== nodes:"; ros2 node list 2>/dev/null | grep -E "serial_base|odom_to_tf|lift_bridge" | sort
    ;;
stop)
    pkill -f 'robot_bringup.launc[h].py' 2>/dev/null
    echo stopped
    ;;
lift)
    echo "== before:"; timeout 5 ros2 topic echo --once /lift_state 2>/dev/null | head -2
    ros2 topic pub --once /lift_cmd std_msgs/String "{data: up}" > /dev/null 2>&1
    sleep 3
    echo "== after up:"; timeout 5 ros2 topic echo --once /lift_state 2>/dev/null | head -2
    ros2 topic pub --once /lift_cmd std_msgs/String "{data: down}" > /dev/null 2>&1
    sleep 3
    echo "== after down:"; timeout 5 ros2 topic echo --once /lift_state 2>/dev/null | head -2
    ;;
status)
    echo "== topics:"; ros2 topic list 2>/dev/null | grep -E "odom|lift|scan|camera" | sort | head -10
    echo "== rates:"
    for t in /odom_raw /odom /scan; do
        printf '%-12s ' "$t"
        timeout 6 ros2 topic hz "$t" 2>/dev/null | grep average | head -1 || echo "(no data)"
    done
    ;;
esac
