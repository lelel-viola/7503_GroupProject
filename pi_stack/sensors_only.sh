#!/bin/bash
# Sensors + HTTP telemetry only.  Never starts the game manager, never drives.
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"

pkill -9 -f 'mission_supervisor' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
pkill -9 -f 'tools/lidar_pose.py' 2>/dev/null
pkill -9 -f 'robot_bringup' 2>/dev/null
pkill -9 -f 'oradar_lidar/lib' 2>/dev/null
pkill -9 -f 'camera_ros/lib' 2>/dev/null
pkill -9 -f 'qr_scanner/lib' 2>/dev/null
pkill -9 -f 'serial_base.py' 2>/dev/null
pkill -9 -f 'lidar_watchdog.py' 2>/dev/null
pkill -9 -f 'odom_to_tf.py' 2>/dev/null
pkill -9 -f 'tools/real_feed.py' 2>/dev/null
pkill -9 -f 'static_transform_publisher' 2>/dev/null
sleep 2
rm -f /dev/shm/fastrtps_* 2>/dev/null

setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
    serial_port:=/dev/esp32 serial_publish_odom:=true publish_odom_tf:=true \
    > /tmp/bringup.log 2>&1 &
sleep 12
setsid nohup python3 "$HOME/7503_GroupProject/pi_stack/tools/real_feed.py" --port 8097 \
    > /tmp/real_feed.log 2>&1 &
sleep 6

echo "== processes =="
pgrep -af 'robot_bringup|oradar_scan|camera_node|qr_node|serial_base|real_feed' |
    sed 's/ --ros-args.*//' | cut -c1-80
echo "== http =="
curl -s -o /tmp/now2.jpg -w 'cam.jpg %{http_code} %{size_download} bytes\n' \
    http://127.0.0.1:8097/cam.jpg
curl -s -m 5 http://127.0.0.1:8097/telemetry.json |
    python3 -c "import sys,json;d=json.load(sys.stdin);print('rates',d.get('rates'));print('odom',d.get('odom'));print('qr',d.get('qr'))"
