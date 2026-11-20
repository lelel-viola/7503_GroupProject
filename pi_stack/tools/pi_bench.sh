#!/usr/bin/env bash
# Whole-mission bench run: real wheels + real servo, synthetic QR geometry.
#
#   Nav2 in desk topology (static map->odom, AMCL off) drives the route;
#   serial_base turns /cmd_vel into "V vx vy wz" and /odom_raw back into /odom;
#   /lift_cmd becomes an S1 servo angle on the real board;
#   mission_supervisor --geometry publishes /qr_detection from odometry, so the
#   state machine docks, lifts and drops exactly as it will on the field.
#
# The robot never needs to move through space: with the wheels off the ground
# Nav2 finishes the whole eight-minute mission in odom space.
#
#   pi_bench.sh            # run in the foreground, Ctrl-C stops everything
#   pi_bench.sh --detach   # background, log in ~/dase7503/bench.log
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
export SUPERVISOR_GEOMETRY=1

bash /tmp/pi_kill_all.sh > /dev/null 2>&1
sleep 2

cd "$HOME/7503_GroupProject/pi_stack"
if [ "${1:-}" = "--detach" ]; then
    setsid nohup ./src/robot_bringup/scripts/start_match.sh --bench --supervisor \
        > "$HOME/dase7503/bench.log" 2>&1 < /dev/null &
    sleep 2
    echo "bench running; log: $HOME/dase7503/bench.log"
else
    exec ./src/robot_bringup/scripts/start_match.sh --bench --supervisor
fi
