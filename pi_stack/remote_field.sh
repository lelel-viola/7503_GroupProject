#!/bin/bash
# FIELD mission: the real chassis is the only source of odometry.
#
# remote_table3.sh is the bench stack -- it runs fake_base, which integrates
# /cmd_vel into a perfect odom while the wheels spin in the air.  On the field
# that would drive a fiction, so this script drops fake_base, lets serial_base
# publish /odom + odom->base_link, and pins odom to the start pad with a static
# map->odom (the same numbers start_match.sh used for the jig).
set +u
T0=$(date +%s)
stamp() { echo "[start +$(( $(date +%s) - T0 ))s] $*"; }

START_X=${START_X:-2.72}
START_Y=${START_Y:-1.00}
START_YAW=${START_YAW:-3.14159}

for pat in 'hw_demo' 'game_manager' 'navigation.launch.py' 'fake_base' 'slam_toolbox' \
           'robot_bringup.launch.py' 'mission_supervisor' 'real_feed' 'ready_probe' \
           'scan_fix' 'auto_tour' 'auto_map' 'map_one'; do
  pkill -9 -f "$pat" 2>/dev/null
done
pkill -9 -f 'camera_ros/camera_node|qr_scanner/qr_node|oradar_lidar/oradar_scan|serial_base|odom_to_tf|lidar_watchdog' 2>/dev/null
pkill -9 -f 'static_transform_publisher' 2>/dev/null
sleep 1
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
stamp "old stack cleared"

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 9

wait_log() {
  local f="$1" pat="$2" lim="$3" label="$4" t=$SECONDS
  while :; do
    if [ -f "$f" ] && grep -aqE "$pat" "$f"; then stamp "ready: $label"; return 0; fi
    if [ $((SECONDS - t)) -ge "$lim" ]; then stamp "TIMEOUT ${lim}s: $label (continuing)"; return 1; fi
    sleep 0.3
  done
}

wait_probe() {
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

# --- the chassis is the odometry source this time -------------------------------
setsid nohup ros2 launch robot_bringup robot_bringup.launch.py serial_port:=/dev/esp32 \
    serial_publish_odom:=true publish_odom_tf:=true > /tmp/tb_bringup.log 2>&1 &
stamp "bringup launched (real odom)"
wait_probe "odom" 25 "odom"
wait_probe "scan" 10 "scan (optional)"

# odom starts at the start pad, so map->odom carries the pad's field pose.
setsid nohup ros2 run tf2_ros static_transform_publisher \
    --x "$START_X" --y "$START_Y" --z 0 --yaw "$START_YAW" --pitch 0 --roll 0 \
    --frame-id map --child-frame-id odom > /tmp/tb_maptf.log 2>&1 &
stamp "map->odom pinned at ($START_X, $START_Y, $START_YAW)"

# --- lidar mount -----------------------------------------------------------------
# The sensor moved to the rear of the chassis on 2026-11-25 and now looks
# backwards, so its 0 deg points at -x.  Everything downstream is frame-driven,
# so the fix is the static link, not a magic angle pasted into five scripts:
#   TF yaw = -(bearing at which the chassis nose appears in the scan)
# With the nose at ~180 deg that is yaw = pi.  Measure it, do not assume:
#   python3 tools/lidar_mount_cal.py     # prints this exact line
# LIDAR_TF=0 leaves the link to whoever else publishes it (the driver may).
LIDAR_TF=${LIDAR_TF:-0}
LIDAR_X=${LIDAR_X:--0.130}
LIDAR_Y=${LIDAR_Y:-0.0}
LIDAR_Z=${LIDAR_Z:-0.065}
LIDAR_YAW=${LIDAR_YAW:-3.14159}
if [ "$LIDAR_TF" = 1 ]; then
  setsid nohup ros2 run tf2_ros static_transform_publisher \
      --x "$LIDAR_X" --y "$LIDAR_Y" --z "$LIDAR_Z" \
      --yaw "$LIDAR_YAW" --pitch 0 --roll 0 \
      --frame-id base_link --child-frame-id lidar > /tmp/tb_lidartf.log 2>&1 &
  stamp "base_link->lidar ($LIDAR_X, $LIDAR_Y, $LIDAR_Z, yaw $LIDAR_YAW)"
fi

setsid nohup ros2 launch game_manager game_manager.launch.py use_nav2:=false use_docking:=true \
    direct_drive:=true direct_speed:=0.26 mission_timeout:=600.0 > /tmp/tb_gm.log 2>&1 &
setsid nohup python3 tools/real_feed.py --port 8097 > /tmp/tb_feed.log 2>&1 &
stamp "game_manager + telemetry feed launched"
wait_log /tmp/tb_gm.log 'game_manager ready|DRY RUN' 45 "game_manager"
wait_log /tmp/tb_feed.log 'serving|listening|8097' 25 "telemetry feed"

setsid nohup python3 tools/mission_supervisor.py --geometry --timeout 900 > /tmp/tb_sup.log 2>&1 &
stamp "mission supervisor launched"
wait_log /tmp/tb_gm.log "qr in: 'START'|state -> DRIVE_TO_RACK" 60 "mission started"
stamp "mission running"

echo "=== pose check ==="
timeout 8 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -A3 'Translation' | head -6
echo "=== gm ==="; tail -n 8 /tmp/tb_gm.log
