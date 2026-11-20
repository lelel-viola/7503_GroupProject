#!/usr/bin/env bash
# One-command demo: teardown -> live dashboard -> SLAM scan -> save field map
# -> full mission on the real wheels/servo, all watched on http://<pi>:8095/
#
#   live_demo.sh map      only the mapping pass (≈4 min)
#   live_demo.sh mission  only the mission on the saved map (≈3 min)
#   live_demo.sh all      mapping then mission (default)
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
WHAT="${1:-all}"
VIEW_PORT="${VIEW_PORT:-8095}"
LOG="${HOME}/dase7503/logs"
mkdir -p "$LOG"

source_setup() {
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    # shellcheck disable=SC1091
    if [ -f "$HOME/lidar_ros_ws/install/setup.bash" ]; then source "$HOME/lidar_ros_ws/install/setup.bash"; fi
    # shellcheck disable=SC1091
    if [ -f "$HOME/camera_ws/install3/setup.bash" ]; then source "$HOME/camera_ws/install3/setup.bash"; fi
    set -e
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
}

say() { printf '\n=== %s ===\n' "$*"; }

teardown() {
    say "teardown"
    bash "$HERE/pi_teardown.sh" >/dev/null 2>&1 || true
    sleep 2
}

start_view() {
    if pgrep -f "live_vie[w].py" >/dev/null; then
        say "live view already up on :$VIEW_PORT"
        return
    fi
    say "live view on :$VIEW_PORT"
    ( source_setup
      nohup python3 "$HERE/live_view.py" --port "$VIEW_PORT" \
          >"$LOG/live_view.log" 2>&1 & )
    sleep 3
    curl -s -o /dev/null -w '  field.png %{http_code}\n' "http://127.0.0.1:$VIEW_PORT/field.png" || true
}

do_map() {
    say "mapping: fake base + synthetic lidar + slam_toolbox + scout loop"
    ( source_setup
      ros2 launch robot_navigation fake_base.launch.py >"$LOG/fake_base.log" 2>&1 & echo $! >"$LOG/live_fake.pid"
      sleep 3
      nohup python3 "$HERE/fake_lidar.py" --params-file \
          "$REPO/pi_stack/src/game_manager/config/game_params.yaml" >"$LOG/fake_lidar.log" 2>&1 &
      echo $! >"$LOG/live_lidar.pid"
      sleep 2
      ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
          slam_params_file:="$REPO/pi_stack/src/robot_navigation/config/slam_toolbox.yaml" \
          >"$LOG/slam.log" 2>&1 & echo $! >"$LOG/live_slam.pid"
      sleep 6
      python3 "$HERE/scout_scan.py" >"$LOG/scout.log" 2>&1 || true
      sleep 3
      python3 "$HERE/tf_probe.py" map odom >"$LOG/tf_probe.log" 2>&1 || true
      ros2 run nav2_map_server map_saver_cli -f "$LOG/scanned" >"$LOG/map_saver.log" 2>&1 || true
    )
    if [ -f "$LOG/scanned.pgm" ]; then
        say "map saved, aligning to the field frame"
        ( source_setup
          python3 "$HERE/fix_scanned_map.py" "$LOG/scanned.pgm" "$LOG/scanned.yaml" \
              --out "$REPO/pi_stack/src/robot_navigation/maps/field_scanned_aligned" || true
          python3 "$HERE/mark_racks_traversable.py" \
              --map "$REPO/pi_stack/src/robot_navigation/maps/field_scanned_aligned.pgm" \
              --params-file "$REPO/pi_stack/src/game_manager/config/game_params.yaml" || true
        )
    fi
    kill "$(cat "$LOG/live_slam.pid")" "$(cat "$LOG/live_lidar.pid")" "$(cat "$LOG/live_fake.pid")" \
        2>/dev/null || true
    sleep 2
}

do_mission() {
    say "mission: real wheels + servo, camera + lidar, scanned field map"
    ( source_setup
      cd "$REPO"
      nohup bash pi_stack/src/robot_bringup/scripts/start_match.sh --bench --supervisor \
          >"$LOG/live_mission.log" 2>&1 &
      echo $! >"$LOG/live_mission.pid"
    )
    sleep 8
    grep -E "^(mode|base|map|Nav2)" "$LOG/live_mission.log" 2>/dev/null | tail -4 || true
}

teardown
start_view
case "$WHAT" in
    map)     do_map ;;
    mission) do_mission ;;
    *)       do_map; sleep 3; do_mission ;;
esac
say "watch it at http://$(hostname -I | awk '{print $1}'):$VIEW_PORT/"
