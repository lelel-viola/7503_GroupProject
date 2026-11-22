#!/usr/bin/env bash
# Teleop mode: bring the robot up, no mission, no fake odometry.
# The laptop drives it through the page (8790) -> real_feed (8097) -> /cmd_vel.
for pat in 'lidar_ros_ws/install/lib' 'robot_bringup' 'camera_ws/install3/lib' \
           'camera_ros' 'oradar' 'slam_toolbox' 'real_feed.py' 'mission_supervisor.py' \
           'game_manager' 'fake_base' 'live_stream.py' 'static_transform_publisher' 'qr_scanner'; do
  pkill -9 -f "$pat" 2>/dev/null
done
sleep 3
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

echo "== bringup (real wheels, real odometry)"
setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
    serial_port:=/dev/esp32 publish_odom_tf:=true serial_publish_odom:=true \
    > /tmp/tel_bringup.log 2>&1 &
sleep 20
ros2 node list 2>/dev/null | sort | uniq -c | head -n 12

echo "== telemetry bridge"
setsid nohup python3 tools/real_feed.py --port 8097 > /tmp/tel_feed.log 2>&1 &
sleep 5
curl -s --max-time 4 http://127.0.0.1:8097/telemetry.json | head -c 220
echo
echo "== teleop ready: page http://<laptop>:8790/  (T to arm, WASD, Q/E, R/F)"
