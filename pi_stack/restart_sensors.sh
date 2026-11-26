#!/bin/bash
# Restart only the sensor stack (never the game manager), then show the wall
# assignment of one fitted pose.
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"

pkill -9 -f 'robot_bringup' 2>/dev/null
pkill -9 -f 'oradar_lidar/lib' 2>/dev/null
pkill -9 -f 'camera_ros/lib' 2>/dev/null
pkill -9 -f 'qr_scanner/lib' 2>/dev/null
pkill -9 -f 'serial_base.py' 2>/dev/null
pkill -9 -f 'lidar_watchdog.py' 2>/dev/null
pkill -9 -f 'odom_to_tf.py' 2>/dev/null
sleep 2

setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
    serial_port:=/dev/esp32 serial_publish_odom:=true publish_odom_tf:=true \
    > /tmp/bringup.log 2>&1 &
sleep 16

cd "$HOME/7503_GroupProject/pi_stack" || exit 1
timeout 25 python3 tools/lidar_pose.py --print --mirror --debug --pin-yaw 180 \
    --off-x 2.72 --off-y 1.00 --off-yaw 180 \
    --x0 0.0 --y0 0.0 --w 3.02 --h 2.00 --seconds 6 2>&1 | tail -n 12
