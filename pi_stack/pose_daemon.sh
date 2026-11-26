#!/usr/bin/env bash
# Restart the pose solver with a clean FastDDS shared-memory pool.
# Symptom this fixes: `ros2 topic info` shows the publisher, `ros2 topic hz` says
# "does not appear to be published yet", and subscribers get nothing -- discovery
# works over UDP but the SHM segments are stale, so no payload ever arrives.
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack"

for p in $(pgrep -f 'lidar_pose\.py'); do kill -9 "$p" 2>/dev/null; done
sleep 1
ls /dev/shm/fastrtps_* >/dev/null 2>&1 && rm -f /dev/shm/fastrtps_*
echo "shm: $(ls /dev/shm | tr '\n' ' ')"

setsid nohup python3 tools/lidar_pose.py --publish --mirror --yaw-deg 90 --frames 8 \
    --off-x 2.72 --off-y 1.00 --off-yaw 180 \
    > /tmp/lidar_pose_daemon.log 2>&1 &
sleep 10
echo "== hz =="
timeout 8 ros2 topic hz /lidar_pose 2>&1 | head -3
echo "== log =="
grep -E 'pose \(' /tmp/lidar_pose_daemon.log | tail -2
