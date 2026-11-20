#!/usr/bin/env bash
# Bring up the real chassis + servo and run the watchable motion demo.
#   1. serial_base (real wheels + lift servo over /dev/esp32)
#   2. live view on :8095  (open http://<pi>:8095/hw for the wheel/servo page)
#   3. hw_demo: forward/back, strafe, spin, lift up/down, twice
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="${HOME}/dase7503/logs"
mkdir -p "$LOG"

set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/lidar_ros_ws/install/setup.bash" ] && source "$HOME/lidar_ros_ws/install/setup.bash"
[ -f "$HOME/camera_ws/install3/setup.bash" ] && source "$HOME/camera_ws/install3/setup.bash"
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

echo "== clearing leftovers"
bash "$HERE/pi_teardown.sh" >/dev/null 2>&1 || true

echo "== serial_base on /dev/esp32 (publishes /odom_raw from the encoders)"
if [ ! -e /dev/esp32 ]; then
    echo "!! /dev/esp32 missing - is the ESP32 plugged in?" >&2
    exit 1
fi
ros2 run robot_bringup serial_base.py --ros-args -p port:=/dev/esp32 -p publish_odom:=true \
    >"$LOG/hw_base.log" 2>&1 &
BASE_PID=$!
sleep 3
ros2 run robot_bringup odom_to_tf.py >"$LOG/hw_odomtf.log" 2>&1 &
OTF_PID=$!
sleep 2

echo "== live view on :8095"
(setsid "$HERE/view_run.sh" 8095 >"$LOG/lv_hw.log" 2>&1 &)
sleep 6

echo "== motion demo (watch the wheels; page: http://$(hostname -I | awk '{print $1}'):8095/hw)"
python3 "$HERE/hw_demo.py" --cycles "${1:-2}" 2>&1 | tee "$LOG/hw_demo.log"

kill "$BASE_PID" "$OTF_PID" 2>/dev/null || true
echo "== done"
