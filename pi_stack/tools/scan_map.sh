#!/usr/bin/env bash
# Build a field map off-site: fake base + synthetic lidar + slam_toolbox.
#
# The real MS200 sees the room, not the field, so this rehearsal replaces it
# with `fake_lidar` (rays cast against the known walls and the four racks) and
# drives a virtual base around with `scout_scan`.  The resulting pgm has the
# racks in it, which `field.pgm` (drawn from the assignment sheet) does not.
#
#   ./scan_map.sh [--map DIR] [--no-racks]
#
# Requires: robot_navigation installed (fake_base), slam_toolbox, and
# pi_stack/tools/{fake_lidar,scout_scan}.py on the robot.
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
MAPS="$REPO/pi_stack/src/robot_navigation/maps"
OUT="$MAPS/field_scanned"
RACKS=1

while [ $# -gt 0 ]; do
    case "$1" in
        --map) MAPS="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --no-racks) RACKS=0; shift ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done

# ROS setup.bash reads unset variables; keep -u off while sourcing.
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

LOG="${HOME}/dase7503/logs"
mkdir -p "$LOG" "$(dirname "$OUT")"

cleanup() {
    for pat in 'scout_sca[n]' 'fake_lida[r]' 'fake_bas[e]' 'slam_toolbo[x]' 'oradar_sca[n]'; do
        pkill -f "$pat" 2>/dev/null || true
    done
}
trap cleanup EXIT

echo "== clearing leftovers"
cleanup
sleep 1

echo "== fake base (odometry only, starts at the START pad)"
ros2 launch robot_navigation fake_base.launch.py > "$LOG/scan_base.log" 2>&1 &
sleep 3

echo "== synthetic lidar ($([ $RACKS -eq 1 ] && echo 'walls + 4 racks' || echo 'walls only'))"
python3 "$HERE/fake_lidar.py" --ros-args \
    -p params_file:="$REPO/pi_stack/src/game_manager/config/game_params.yaml" \
    -p publish_racks:=$([ $RACKS -eq 1 ] && echo true || echo false) \
    > "$LOG/scan_lidar.log" 2>&1 &
sleep 2

echo "== slam_toolbox"
# The stock launch defaults to base_footprint; this robot has base_link only,
# so without the repo config slam_toolbox logs "Failed to compute odom pose"
# forever and never publishes /map.
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
    slam_params_file:="$REPO/pi_stack/src/robot_navigation/config/slam_toolbox.yaml" \
    > "$LOG/scan_slam.log" 2>&1 &
sleep 6

echo "== driving the sweep"
python3 "$HERE/scout_scan.py" > "$LOG/scan_scout.log" 2>&1 || true
sleep 3

echo "== recording map -> odom"
MAP_TO_ODOM="$(python3 "$HERE/tf_probe.py" map odom || echo '0 0 0')"
echo "   map->odom = $MAP_TO_ODOM"

echo "== saving map to $OUT"
ros2 run nav2_map_server map_saver_cli -f "$OUT" --ros-args \
    -p save_map_timeout:=10.0 -p free_thresh_default:=0.25 \
    -p occupied_thresh_default:=0.65 | tail -2

ls -l "$OUT".* 2>/dev/null || true

# slam's map frame is a scan-match decision, not the field frame; rotate the pgm
# back so game_params coordinates land where the course sheet says they do.
python3 "$HERE/fix_scanned_map.py" "$OUT.pgm" --map-to-odom $MAP_TO_ODOM \
    --origin -0.35 -0.35 --out "${OUT}_aligned.pgm"

# The robot lifts each rack from underneath, so a rack painted as lethal makes
# the planner refuse to leave that cell ("Failed to create plan ... tolerance").
# Repaint the rack clusters as traversable-but-expensive and switch the yaml to
# mode: scale, which is the only mode that keeps a 100 value as cost 100.
python3 "$HERE/mark_racks_traversable.py" --map "${OUT}_aligned.pgm" \
    --yaml "${OUT}_aligned.yaml"
