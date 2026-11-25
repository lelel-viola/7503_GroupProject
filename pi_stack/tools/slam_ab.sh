#!/usr/bin/env bash
# A/B the two suspects behind the starburst map: the scan_fix resampler and the
# scan matcher.  Four things can be wrong and only two of them are in this loop,
# so run the same one-metre drive three times:
#   1. raw /scan, matching on
#   2. raw /scan, matching off   -> pure odometry projection, no correction
#   3. /scan_fixed, matching on  -> what we have been saving so far
# The robot walks back and forth along a corridor it already cleared.
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

sign=1
run_config () {
    local name="$1" topic="$2" matching="$3"
    pkill -9 -f 'async_slam_toolbox_[n]ode' 2>/dev/null
    sleep 2
    sed -i "s|^    scan_topic: .*|    scan_topic: $topic|" "$HOME/maps/slam_wild.yaml"
    setsid nohup ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
        --params-file "$HOME/maps/slam_wild.yaml" \
        -p use_scan_matching:=$matching >/tmp/slam_$name.log 2>&1 </dev/null &
    sleep 6
    ros2 lifecycle set /slam_toolbox configure >/dev/null 2>&1
    ros2 lifecycle set /slam_toolbox activate >/dev/null 2>&1
    sleep 3
    echo "== $name  (topic $topic, matching $matching)  slam: $(ros2 lifecycle get /slam_toolbox 2>&1)"
    timeout 120 python3 -u tools/drive_dist.py --dist 1.000 --speed 0.15 --sign $sign 2>&1 | tail -2
    sign=$((sign * -1))
    sleep 4
    python3 -u tools/save_map.py --out "$HOME/maps/cfg_$name" 2>&1 | tail -1
}

run_config raw_match    /scan        true
run_config raw_nomatch  /scan        false
pkill -9 -f 'tools/[s]can_fix' 2>/dev/null
setsid nohup python3 -u tools/scan_fix.py >/tmp/scan_fix.log 2>&1 </dev/null &
sleep 2
run_config fix_match    /scan_fixed  true
echo "done"
