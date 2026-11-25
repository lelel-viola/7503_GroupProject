#!/bin/bash
# One command for mapping: it brings the stack up, hands you the keyboard, and
# saves the map the moment you press Ctrl-C.  Safe to run again and again.
#
#   ssh -t rsi-bd-11@192.168.43.51 'bash ~/7503_GroupProject/pi_stack/tools/map_one.sh'
#
# Ctrl-C stops the car (the firmware drops the motors 300 ms after the last
# command) and saves ~/maps/field_manual_<HHMM>.pgm together with its yaml.

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

SPEED="${SPEED:-0.08}"
TURN="${TURN:-0.8}"

have() { pgrep -f "$1" > /dev/null; }

# --- 1. get the publishers of /cmd_vel out of the way -----------------------
for pat in 'tools/real_feed' 'game_manager' 'fake_base'; do
    if have "$pat"; then
        echo "stopping $pat (it also publishes /cmd_vel)"
        pkill -9 -f "$pat"
        sleep 1
    fi
done

# --- 2. bring up whatever is missing ---------------------------------------
if ! have 'serial_base.py'; then
    echo "starting robot_bringup"
    setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
        serial_port:=/dev/esp32 publish_odom_tf:=true serial_publish_odom:=true \
        > /tmp/map_bringup.log 2>&1 < /dev/null &
    sleep 12
fi

if ! have 'tools/scan_fix'; then
    echo "starting scan_fix"
    setsid nohup python3 tools/scan_fix.py > /tmp/map_scanfix.log 2>&1 < /dev/null &
    sleep 2
fi

if ! have 'slam_toolbox'; then
    echo "starting slam_toolbox"
    setsid nohup ros2 run slam_toolbox async_slam_toolbox_node \
        --ros-args --params-file "$HOME/maps/slam_wild.yaml" \
        > /tmp/map_slam.log 2>&1 < /dev/null &
    sleep 8
fi

case "$(ros2 lifecycle get /slam_toolbox 2>/dev/null)" in
    *active*) ;;
    *inactive*) ros2 lifecycle set /slam_toolbox activate > /dev/null ;;
    *)          ros2 lifecycle set /slam_toolbox configure > /dev/null
                sleep 3
                ros2 lifecycle set /slam_toolbox activate > /dev/null ;;
esac

# --- 3. do not hand over the keyboard until the scan is actually flowing ---
for i in $(seq 1 10); do
    rate=$(timeout 4 ros2 topic hz /scan_fixed 2>&1 | grep -o 'average rate: [0-9.]*' | head -1)
    [ -n "$rate" ] && break
    sleep 2
done

echo
echo "=========================================================="
echo " scan   : ${rate:-NO FRAMES -- check: ros2 topic hz /scan}"
echo " slam   : $(ros2 lifecycle get /slam_toolbox 2>&1)"
echo " tf     : $(timeout 4 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -m1 Translation)"
echo " map    : $(timeout 5 ros2 topic echo /map --once --field info 2>&1 \
                  | grep -E 'width|height' | tr -d ' ' | tr '\n' ' ')"
echo "=========================================================="
echo " speed ${SPEED} m/s, turn ${TURN} rad/s"
echo " i forward   , back   j left   l right   k stop   q/z faster/slower"
echo " Ctrl-C  ->  stops the car and saves the map"
echo

# --- 4. save ---------------------------------------------------------------
# Ctrl-C reaches the whole process group, so the shell may get it too.  The
# trap makes sure the map lands on disk either way.
SAVED=0
name="field_manual_$(date +%H%M)"

save_map() {
    [ "$SAVED" = "1" ] && return
    SAVED=1
    sleep 2
    echo
    echo "saving ~/maps/$name"
    timeout 60 python3 -u "$HOME/7503_GroupProject/pi_stack/tools/save_map.py" \
        --out "$HOME/maps/$name"
    report
}

report() {
python3 - "$HOME/maps/$name.pgm" <<'PY'
import sys
try:
    f = open(sys.argv[1], 'rb')
    assert f.readline().strip() == b'P5'
    w, h = [int(v) for v in f.readline().split()]
    f.readline()
    px = f.read()
except Exception as e:
    print('could not read the pgm:', e)
    sys.exit()
occ = sum(1 for b in px if b < 30)
free = sum(1 for b in px if b > 200)
print('map %dx%d @ 0.05 m   occupied %d   free %d   (%.1f x %.1f m)'
      % (w, h, occ, free, w * 0.05, h * 0.05))
if occ < 400:
    print('only %d occupied cells -- walls are still missing, drive closer to them' % occ)
PY

echo
echo "pull it over:"
echo "  scp -i C:\\Workplace\\.ai-ssh\\rsi-bd-11_ed25519 rsi-bd-11@192.168.43.51:'~/maps/$name.pgm' ."
echo "restore the normal stack:"
echo "  cd ~/7503_GroupProject/pi_stack && setsid nohup bash ./remote_teleop.sh > /tmp/teleop.log 2>&1 < /dev/null &"
}

trap 'save_map' INT TERM HUP

# --- 5. drive.  Ctrl-C saves and exits -------------------------------------
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -p speed:="$SPEED" -p turn:="$TURN"

save_map
