#!/usr/bin/env bash
# One full coverage tour with the guard off, then save whatever slam built.
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

echo "slam: $(ros2 lifecycle get /slam_toolbox 2>&1)"
echo "scan_fix: $(pgrep -c -f 'tools/[s]can_fix') process(es)"

TOUR_GUARD=0 TOUR_SPEED=0.07 timeout 420 python3 -u tools/auto_tour.py 2>&1 | tail -n 40

echo "-- settling --"
sleep 5
python3 -u tools/save_map.py --out "$HOME/maps/tour_full" 2>&1 | tail -1
echo "done"
