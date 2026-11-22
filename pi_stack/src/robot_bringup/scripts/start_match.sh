#!/usr/bin/env bash
# One-command launcher for a whole match run on the Raspberry Pi.
#
#   start_match.sh                  field: sensors + Nav2 (synthetic map) + game_manager
#   start_match.sh --desk           desk:  sensors + fake_base + Nav2 desk_mode + game_manager
#   start_match.sh --bench          bench: desk topology but the REAL wheels/servo
#                                   over /dev/esp32 (wheels off the ground); no fake_base
#   start_match.sh --map ~/field_map.yaml
#                                   field: sensors + Nav2 on a Cartographer map
#   start_match.sh --calibrated     park the car in the screw-on jig: the start
#                                   pose becomes the jig pose (default
#                                   2.8955, 1.0500, pi), so map->odom is the same
#                                   constant for the mapping run and for the match.
#                                   Override with --jig-x/--jig-y/--jig-yaw or the
#                                   JIG_X/JIG_Y/JIG_YAW environment variables.
#   start_match.sh --odom-tf        field with the chassis: start bringup with
#                                   publish_odom_tf:=true (/odom_raw -> /odom + TF,
#                                   and /lift_cmd -> servo_s1)
#   start_match.sh --qr-side 0.05   printed QR code side in metres (MEASURE it:
#                                   the distance to the rack scales with it)
#   start_match.sh --no-docking     old behaviour: lift at the approach pose, no
#                                   docking motion (use for a first Nav2-only test)
#   start_match.sh --desk --supervisor
#                                   hands-free desk rehearsal: also injects
#                                   START / RACKx / END
#   start_match.sh --foxglove       also start foxglove_bridge on port 8765,
#                                   for Foxglove Studio on another machine
#   start_match.sh --rviz           also start RViz on the Pi's display
#                                   (works from SSH and from the desktop)
#
# Everything runs in its own session and logs to ~/dase7503/logs/<name>.log.
# Ctrl-C stops all of it.
#
# Sensors already running?  The script detects robot_bringup and skips it,
# so it is safe to run this after starting the bringup by hand.

set -euo pipefail

# ROS_DOMAIN_ID must match the chassis firmware: chassis_firmware/sdkconfig has
# CONFIG_MICRO_ROS_DOMAIN_ID=20. The Pi's shell defaults to 0, so without this
# the agent connects but the board's /odom and the Pi's /scan live in two
# different DDS domains - `ros2 node list` looks empty and Nav2 gets no odom.
# Override for a one-off run with `ROS_DOMAIN_ID=0 start_match.sh`.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

DESK=0
SENSORS=1
SUPERVISOR=0
ODOM_TF=0
DOCKING=1
QR_SIDE=""
FOXGLOVE=0
RVIS=0
MAP=""
SERIAL_PORT=""
BENCH=0
# bench only: replay the recorded simulation polyline when the file exists
# The recorded sim route is opt-in: it assumes every leg starts exactly
# where the previous one ended, and it ignores racks already parked in the
# destination zone, so replaying it verbatim cuts through them.  A* stays
# the default; set ROUTE_SCRIPT=... to compare against a recording.
ROUTE_SCRIPT=${ROUTE_SCRIPT:-}
[ -f "$ROUTE_SCRIPT" ] || ROUTE_SCRIPT=
LOWPOWER=0
ULTRA=0
TRIM_NAV2=${TRIM_NAV2:-0}
# Start pose the field map is built around (must match game_params.yaml).
START_X="2.72"
START_Y="1.00"
START_YAW="3.14159"
# Calibrated placement: the car is parked in a screw-on jig so the SAME physical
# pose is used for the mapping run and for the match.  map->odom then becomes a
# constant.  --calibrated swaps the start pose for these numbers.
JIG_X="${JIG_X:-2.8955}"
JIG_Y="${JIG_Y:-1.0500}"
JIG_YAW="${JIG_YAW:-3.14159}"
CALIB=0

usage() {
    sed -n '2,/^$/p' "$0" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        --desk) DESK=1 ;;
        --bench)
            # Bench run: desk topology (static map->odom, no AMCL) but the real
            # wheel/servo base instead of fake_base.  Put the robot on blocks with
            # the wheels free so Nav2 finishes the whole mission in odom space.
            DESK=1
            BENCH=1
            [ -n "$SERIAL_PORT" ] || SERIAL_PORT=/dev/esp32
            ;;
        --low-power) LOWPOWER=1 ;;
        --ultra-low) LOWPOWER=1 ULTRA=1 ;;
        --serial-port)
            SERIAL_PORT="${2:?--serial-port needs a device}"
            shift
            ;;
        --no-sensors) SENSORS=0 ;;
        --supervisor) SUPERVISOR=1 ;;
        --odom-tf) ODOM_TF=1 ;;
        --calibrated)
            # Park the car in the jig: the start pose becomes the jig pose, so
            # map->odom is the same constant at mapping time and at match time.
            CALIB=1
            START_X="$JIG_X"
            START_Y="$JIG_Y"
            START_YAW="$JIG_YAW"
            ;;
        --jig-x) JIG_X="${2:?--jig-x needs metres}"; shift
            if [ "$CALIB" -eq 1 ]; then START_X="$JIG_X"; fi ;;
        --jig-y) JIG_Y="${2:?--jig-y needs metres}"; shift
            if [ "$CALIB" -eq 1 ]; then START_Y="$JIG_Y"; fi ;;
        --jig-yaw) JIG_YAW="${2:?--jig-yaw needs radians}"; shift
            if [ "$CALIB" -eq 1 ]; then START_YAW="$JIG_YAW"; fi ;;
        --no-docking) DOCKING=0 ;;
        --qr-side)
            QR_SIDE="${2:?--qr-side needs a length in metres}"
            shift
            ;;
        --foxglove) FOXGLOVE=1 ;;
        --rviz) RVIS=1 ;;
        --map)
            MAP="${2:?--map needs a path}"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
    shift
done

if [ "$SUPERVISOR" -eq 1 ] && [ "$DESK" -eq 0 ]; then
    echo "--supervisor only makes sense with --desk" >&2
    exit 2
fi
if [ "$CALIB" -eq 1 ]; then
    # Say the number out loud: everything on the field is measured from it.
    echo "jig pose: x $START_X  y $START_Y  yaw $START_YAW"
    echo "          map->odom is this pose; park the car in the jig and do not nudge it"
fi
if [ -n "$MAP" ] && [ "$DESK" -eq 1 ]; then
    echo "--map and --desk are mutually exclusive" >&2
    exit 2
fi
if [ -n "$MAP" ] && [ ! -f "$MAP" ]; then
    echo "map file not found: $MAP" >&2
    exit 2
fi
SUPERVISOR_PY=${SUPERVISOR_PY:-$HOME/dase7503/mission_supervisor.py}
if [ "$SUPERVISOR" -eq 1 ] && [ ! -f "$SUPERVISOR_PY" ]; then
    echo "missing $SUPERVISOR_PY" >&2
    echo "copy it first:  mkdir -p ~/dase7503/logs && cp <repo>/pi_stack/tools/mission_supervisor.py ~/dase7503/" >&2
    echo "or point at it:  SUPERVISOR_PY=<path> $0 --supervisor ..." >&2
    exit 2
fi

set +u
source /opt/ros/jazzy/setup.bash
for ws in "$HOME/camera_ws/install3/setup.bash" \
          "$HOME/lidar_ros_ws/install/setup.bash"; do
    if [ -f "$ws" ]; then
        source "$ws"
    else
        echo "warning: $ws not found; lidar/camera will not come up" >&2
    fi
done
set -u

if [ "$FOXGLOVE" -eq 1 ] && [ ! -x /opt/ros/jazzy/lib/foxglove_bridge/foxglove_bridge ]; then
    echo "foxglove_bridge is not installed:" >&2
    echo "  sudo apt install ros-jazzy-foxglove-bridge" >&2
    exit 2
fi
if [ "$RVIS" -eq 1 ]; then
    if [ -z "${WAYLAND_DISPLAY:-}${DISPLAY:-}" ]; then
        # Started over SSH: attach to the desktop session's Xwayland server.
        # RViz renders through Ogre/GLX, so Wayland alone is not enough.
        auth_file=$(ls /run/user/"$(id -u)"/.mutter-Xwaylandauth.* 2>/dev/null | head -1)
        if [ -n "$auth_file" ] && [ -S /tmp/.X11-unix/X0 ]; then
            export DISPLAY=:0
            export XAUTHORITY="$auth_file"
            export XDG_RUNTIME_DIR=/run/user/"$(id -u)"
        else
            echo "--rviz needs a display, and no desktop session was found" >&2
            echo "run this from the Pi's desktop terminal instead" >&2
            exit 2
        fi
    fi
fi

LOG_DIR="$HOME/dase7503/logs"
mkdir -p "$LOG_DIR"

PIDS=()
NAMES=()

cleanup() {
    trap - INT TERM EXIT
    echo
    echo "stopping..."
    for pid in "${PIDS[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    sleep 5
    for pid in "${PIDS[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    sleep 2
    for pid in "${PIDS[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    echo "stopped."
}
trap cleanup INT TERM EXIT

start_bg() {  # name command...
    local name="$1"
    shift
    setsid "$@" > "$LOG_DIR/$name.log" 2>&1 < /dev/null &
    local pid=$!
    PIDS+=("$pid")
    NAMES+=("$name")
    printf '  %-12s pid %-6s log %s\n' "$name" "$pid" "$LOG_DIR/$name.log"
}

already_running() {  # pattern description
    if pgrep -f "$1" > /dev/null 2>&1; then
        echo "$2 is already running; stop it first" >&2
        exit 1
    fi
}

echo "mode: $([ "$DESK" -eq 1 ] && echo desk || echo field)$([ -n "$MAP" ] && echo " (map $MAP)")$([ -n "$SERIAL_PORT" ] && echo " + real base $SERIAL_PORT")"
already_running 'navigation.launc[h].py' "Nav2"
already_running 'game_manage[r].launch.py' "game_manager"

if [ "$SENSORS" -eq 1 ]; then
    if pgrep -f 'robot_bringup.launc[h].py' > /dev/null 2>&1; then
        echo "sensors already running; skipping robot_bringup"
        if [ "$ODOM_TF" -eq 1 ]; then
            echo "warning: the running bringup did not get publish_odom_tf:=true" >&2
        fi
    else
        BRINGUP_ARGS=()
        if [ "$ULTRA" -eq 1 ]; then
            # The chassis 5 V stage sags to 4.70 V under a full Nav2 load and the
            # Pi hard-resets.  160x120 @ 1 Hz keeps the camera almost free.
            BRINGUP_ARGS+=(width:=160 height:=120 decode_rate:=1.0 max_width:=160)
        elif [ "$LOWPOWER" -eq 1 ]; then
            # The Pi 5 dropped to 4.72 V and rebooted with camera 640x480 + full
            # Nav2 + the live view running.  Smaller frames and a smaller decode
            # image keep the SoC off the power ceiling (see docs/FIX_NOTES §35).
            BRINGUP_ARGS+=(width:=320 height:=240 decode_rate:=2.0 max_width:=320)
        fi
        if [ "$ODOM_TF" -eq 1 ]; then
            BRINGUP_ARGS+=(publish_odom_tf:=true)
        fi
        if [ -n "$QR_SIDE" ]; then
            BRINGUP_ARGS+=(qr_side:="$QR_SIDE")
        fi
        if [ -n "$SERIAL_PORT" ]; then
            # serial_base publishes /odom_raw; odom_to_tf turns it into /odom and
            # the odom->base_link TF, which Nav2 needs.  It is gated on this flag.
            BRINGUP_ARGS+=(serial_port:="$SERIAL_PORT" publish_odom_tf:=true)
            if [ "$BENCH" -eq 1 ]; then
                # fake_base owns /odom here, so the encoder odometry stays quiet.
                BRINGUP_ARGS+=(publish_odom_tf:=false)
                BRINGUP_ARGS+=(serial_publish_odom:=false)
            fi
        fi
        start_bg bringup ros2 launch robot_bringup robot_bringup.launch.py "${BRINGUP_ARGS[@]}"
    fi
fi

if [ "$BENCH" -eq 1 ]; then
    # Perfect odometry from the fake base, real motion from the wheels: Nav2
    # then drives the same virtual robot as the simulation while the hardware
    # runs, so the whole mission can be rehearsed on a table.
    start_bg fake_base ros2 launch robot_navigation fake_base.launch.py \
        initial_x:="$START_X" initial_y:="$START_Y" initial_yaw:="$START_YAW"
    echo "base: fake_base odometry + real wheels/servo over $SERIAL_PORT"
elif [ "$DESK" -eq 1 ] && [ -z "$SERIAL_PORT" ]; then
    start_bg fake_base ros2 launch robot_navigation fake_base.launch.py
elif [ -n "$SERIAL_PORT" ]; then
    echo "base: real wheels over $SERIAL_PORT (no fake_base)"
fi

NAV_ARGS=(ros2 launch robot_navigation navigation.launch.py)
if [ "$DESK" -eq 1 ]; then
    NAV_ARGS+=(desk_mode:=true)
    # With the real base the odom origin is wherever the wheels were switched
    # on, so put it at the start pose the field map expects.  The fake base
    # already starts there, so it keeps the identity.
    if [ -n "$SERIAL_PORT" ] && [ "$BENCH" -eq 0 ]; then
        # Real odometry starts at (0, 0, 0) where the wheels were switched on.
        NAV_ARGS+=(desk_map_x:="$START_X" desk_map_y:="$START_Y" \
                   desk_map_yaw:="$START_YAW")
    fi
elif [ -n "$MAP" ]; then
    NAV_ARGS+=(map:="$MAP")
fi
if [ "$RVIS" -eq 1 ]; then
    NAV_ARGS+=(rviz:=true)
fi
start_bg nav2 "${NAV_ARGS[@]}"

GM_ARGS=(use_docking:=$([ "$DOCKING" -eq 1 ] && echo true || echo false))
if [ "$BENCH" -eq 1 ] || [ "$DESK" -eq 1 ]; then
    # Rehearsals are not scored: real wheels (bench) or a 4-core Pi with the
    # racks painted into the map (desk) need far more than the 180 s the field
    # allows, and the timeout ends the run mid-drive.
    GM_ARGS+=("mission_timeout:=600.0")
fi
if [ "$BENCH" -eq 1 ]; then
    # Bench: heading-locked straight lines, the way the simulator moves the
    # robot.  Nav2 still runs (it owns the TF tree) but the mission skips it.
    GM_ARGS+=("direct_drive:=true" "direct_speed:=0.18")
        if [ -n "$ROUTE_SCRIPT" ]; then GM_ARGS+=("route_script:=$ROUTE_SCRIPT"); fi
fi
start_bg game_manager ros2 launch game_manager game_manager.launch.py "${GM_ARGS[@]}"

if [ "$FOXGLOVE" -eq 1 ]; then
    start_bg foxglove /opt/ros/jazzy/lib/foxglove_bridge/foxglove_bridge
fi

if [ "$SUPERVISOR" -eq 1 ]; then
    echo "waiting for Nav2 to become active..."
    for _ in $(seq 1 20); do
        state=$(timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1 || true)
        case "$state" in
            active*) echo "Nav2 is active"; break ;;
        esac
        sleep 3
    done
    # OFF by default: lifecycle_manager_navigation bonds to every server it
    # started, so SIGKILLing route_server makes the manager tear the whole
    # navigation stack down ("Failed to re-establish connection ... after
    # maximum timeout") and every goal is rejected.  Trimming has to happen by
    # not launching those nodes at all, not by killing them.  The CPU win came
    # from qr_scanner --max-width 320 instead (85 % -> 47 % of a core).
    if [ "$TRIM_NAV2" -eq 1 ]; then
        for dead in route_serve[r] smoother_serve[r] waypoint_followe[r] \
                    opennav_dockin[g] docking_serve[r]; do
            pkill -f "$dead" 2>/dev/null || true
        done
        echo "trimmed unused Nav2 servers (route/smoother/waypoint/docking)"
    fi

    # 170 s is the scored field window; a bench rehearsal with real wheels on
    # a 4-core Pi takes ~3x longer, so give it the same headroom as the mission.
    SUP_TIMEOUT=170
    # Desk/bench runs share a 4-core Pi with the whole Nav2 stack; a single leg
    # routinely takes a minute or two, so the scored 170 s window would cut the
    # rehearsal short mid-drive and look like a crash.
    { [ "$BENCH" -eq 1 ] || [ "$DESK" -eq 1 ]; } && SUP_TIMEOUT=600
    SUP_ARGS=(--timeout "$SUP_TIMEOUT")
    # On the bench there is no printed rack in front of the camera, so let the
    # supervisor synthesise /qr_detection from the known rack centres - that is
    # the only way a wheels+servo rehearsal can complete a pickup.
    [ "$BENCH" -eq 1 ] && SUP_ARGS+=(--geometry)
    start_bg supervisor python3 "$SUPERVISOR_PY" "${SUP_ARGS[@]}"
fi

echo
echo "stack is up.  watch:"
echo "  ros2 topic echo /game_state"
echo "  ros2 topic echo /game_score"
echo "  ros2 topic echo /qr_detected"
echo "  ros2 topic echo /qr_detection --field data   # plate position (JSON): fwd / left / bearing"
if [ "$FOXGLOVE" -eq 1 ]; then
    echo "  Foxglove Studio: ws://$(hostname -I | awk '{print $1}'):8765"
fi
echo "press Ctrl-C to stop everything."
# Exit when any component exits: in a --supervisor run that is the end of
# the rehearsal, otherwise it means a node died and the stack is unusable.
wait -n || true
