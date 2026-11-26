#!/bin/bash
# 30-second pre-flight: sensors only, never drives the wheels.
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"

echo "== uptime / power =="
uptime -p
vcgencmd get_throttled

echo "== what is already running =="
pgrep -af 'game_manager|mission_supervisor|robot_bringup|real_feed|lidar_pose' |
    sed 's/ --ros-args.*//' | cut -c1-110
echo "(empty = clean)"

echo "== sensors =="
setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
    serial_port:=/dev/esp32 serial_publish_odom:=true publish_odom_tf:=true \
    > /tmp/bringup.log 2>&1 &
sleep 15

curl -s -m 6 http://127.0.0.1:8097/telemetry.json 2>/dev/null |
    python3 -c "import sys,json;d=json.load(sys.stdin);print('rates',d.get('rates'));print('odom',d.get('odom'));print('scan ok' if d.get('rates',{}).get('scan',0)>5 else 'SCAN DEAD')" 2>&1

echo "== camera =="
curl -s -o /tmp/check.jpg -w 'cam.jpg %{http_code} %{size_download} bytes\n' http://127.0.0.1:8097/cam.jpg

echo "== qr scanner =="
timeout 12 ros2 topic echo /qr_detection --once 2>/dev/null | head -n 3
echo "(nothing above = no plate in view right now, fine unless the robot is on the pad)"

echo "== lidar tf =="
timeout 6 ros2 run tf2_ros tf2_echo base_link lidar 2>/dev/null |
    grep -A1 Translation | tr -d '\n'; echo

echo "== done: now run  bash ~/7503_GroupProject/pi_stack/field_now.sh =="
