#!/bin/bash
# Bench stack, start-to-mission in one command.
#
# Every wait below is a readiness gate, not a fixed sleep.  The old script slept
# 57 s in total (5 + 14 + 2 + 10 + 4 + 18 + 2 x 2) because a node that starts
# before its publishers exist is silently deaf: Fast-DDS loses the shared-memory
# port race ("Failed init_port fastrtps_port7000") and then receives nothing, so
# game_manager never sees /tf, every drive falls back to the dry-run timer, and
# the mission "runs" with the wheels standing still.  Gates give the same
# protection without paying for it on a fast machine.
set +u
T0=$(date +%s)
stamp() { echo "[start +$(( $(date +%s) - T0 ))s] $*"; }

# --- clear whatever is left over ------------------------------------------------
for pat in 'hw_demo' 'start_match.sh' 'game_manager' 'navigation.launch.py' 'fake_base' \
           'robot_bringup.launch.py' 'mission_supervisor' 'real_feed' 'ready_probe'; do
  pkill -9 -f "$pat" 2>/dev/null
done
pkill -9 -f 'camera_ros/camera_node|qr_scanner/qr_node|oradar_lidar/oradar_scan|serial_base|odom_to_tf|lidar_watchdog' 2>/dev/null
sleep 1
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
stamp "old stack cleared"

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID=20
# The Fast-DDS shared-memory port collides between this many nodes on one host,
# so every node here talks UDP only.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 9

wait_log() {   # wait_log <file> <regex> <limit-s> <label>
  local f="$1" pat="$2" lim="$3" label="$4" t=$SECONDS
  while :; do
    if [ -f "$f" ] && grep -aqE "$pat" "$f"; then stamp "ready: $label"; return 0; fi
    if [ $((SECONDS - t)) -ge "$lim" ]; then stamp "TIMEOUT ${lim}s: $label (continuing)"; return 1; fi
    sleep 0.3
  done
}

wait_probe() { # wait_probe <need> <limit-s> <label>
  local need="$1" lim="$2" label="$3" log=/tmp/tb_ready.log t=$SECONDS
  : > "$log"
  python3 tools/ready_probe.py --need "$need" --timeout "$lim" >> "$log" 2>&1 &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if [ $((SECONDS - t)) -ge $((lim + 3)) ]; then break; fi
    sleep 0.2
  done
  wait "$pid" 2>/dev/null
  if grep -aq '^ready' "$log"; then stamp "ready: $label ($(grep -a '^seen' "$log" | tr '\n' ' ' | sed 's/  */ /g'))"; return 0; fi
  stamp "TIMEOUT ${lim}s: $label ($(grep -a '^seen' "$log" | tr '\n' ' ' | sed 's/  */ /g'))"
  return 1
}

wait_http() {  # wait_http <url> <limit-s> <label>
  local url="$1" lim="$2" label="$3" t=$SECONDS
  while :; do
    if curl -sf --max-time 1 "$url" > /dev/null 2>&1; then stamp "ready: $label"; return 0; fi
    if [ $((SECONDS - t)) -ge "$lim" ]; then stamp "TIMEOUT ${lim}s: $label (continuing)"; return 1; fi
    sleep 0.3
  done
}

# --- publishers first: bringup and fake_base have nothing in common ------------
setsid nohup ros2 launch robot_navigation fake_base.launch.py \
    initial_x:=2.88 initial_y:=1.00 initial_yaw:=3.1416 > /tmp/tb_fakebase.log 2>&1 &
setsid nohup ros2 launch robot_bringup robot_bringup.launch.py serial_port:=/dev/esp32 \
    serial_publish_odom:=true publish_odom_tf:=false > /tmp/tb_bringup.log 2>&1 &
stamp "bringup + fake_base launched (parallel)"
# /odom comes from fake_base and is all the mission needs.  /scan (lidar) only
# feeds SLAM and the operator view, and a brown-out can latch the lidar motor
# off, so it gets a short best-effort window instead of blocking the start.
wait_probe "odom" 20 "odom"
wait_probe "scan" 8 "scan (optional - lidar may be latched off; unplug/replug its USB)"

# --- then everything that only consumes them, also in parallel ------------------
# Bench localisation: fake_base already publishes odom in the field frame, so
# map->odom stays identity; the start pose lives in the fake_base arguments.
setsid nohup ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 \
    --pitch 0 --roll 0 --frame-id map --child-frame-id odom > /tmp/tb_maptf.log 2>&1 &
setsid nohup ros2 launch game_manager game_manager.launch.py use_nav2:=false use_docking:=true \
    direct_drive:=true direct_speed:=0.26 mission_timeout:=600.0 > /tmp/tb_gm.log 2>&1 &
setsid nohup python3 tools/real_feed.py --port 8097 > /tmp/tb_feed.log 2>&1 &
stamp "map->odom + game_manager + telemetry feed launched (parallel)"
wait_log /tmp/tb_gm.log 'DRY RUN|game_manager ready' 45 "game_manager"
wait_http http://127.0.0.1:8097/telemetry.json 25 "telemetry feed"

# --- supervisor last: it needs /game_state to exist before it publishes START --
setsid nohup python3 tools/mission_supervisor.py --geometry --timeout 900 > /tmp/tb_sup.log 2>&1 &
stamp "mission supervisor launched"
wait_log /tmp/tb_gm.log "qr in: 'START'|state -> DRIVE_TO_RACK" 45 "mission started"
stamp "mission running -- page: http://127.0.0.1:8790/"
echo "=== gm ==="; tail -n 6 /tmp/tb_gm.log
