#!/bin/bash
# Start the desk-side trio used for camera calibration:
#   camera_node  -> /camera/image_raw
#   camera_webview -> http://<pi>:8090/  (live view, capped fps)
#   camera_calibrate --capture  -> records good views
# Idempotent: kills any previous copy first.  Kept in ~/dase7503/bin so it
# survives a reboot (the /tmp copies did not).
set -u
BIN=~/dase7503/bin
LOGS=~/dase7503
REPO=~/7503_GroupProject

stop_all() {
  for pat in "camera_calibrate" "camera_webview" "camera_ros/camera_node" "libexec/camera_node"; do
    pkill -f "$pat" 2>/dev/null
  done
  sleep 2
}

start_cam() {
  setsid nohup "$BIN/cam.sh" > "$LOGS/cam.log" 2>&1 < /dev/null &
}

start_view() {
  setsid nohup "$BIN/view.sh" > "$LOGS/view.log" 2>&1 < /dev/null &
}

start_rec() {
  rm -rf "$LOGS/calib"
  setsid nohup "$BIN/rec.sh" > "$LOGS/calib.log" 2>&1 < /dev/null &
}

case "${1:-all}" in
  all)
    stop_all
    start_cam; sleep 9
    start_view; sleep 5
    start_rec; sleep 5
    ;;
  rec)
    pkill -f "camera_calibrate" 2>/dev/null; sleep 1
    start_rec; sleep 3
    ;;
  view)
    pkill -f "camera_webview" 2>/dev/null; sleep 1
    start_view; sleep 3
    ;;
  *)
    echo "usage: $0 [all|rec|view]" >&2; exit 2;;
esac

echo "== live view : $(curl -s -o /tmp/snap_probe.jpg -w '%{http_code} %{size_download}B' http://127.0.0.1:8090/snap.jpg)"
echo "== capture   : $(head -1 "$LOGS/calib.log" 2>/dev/null)"
echo "== frames    : $(ls "$LOGS/calib" 2>/dev/null | wc -l) saved"
echo "== load      : $(cut -d' ' -f1-3 /proc/loadavg)"
echo "== 5V rail   : $(vcgencmd pmic_read_adc | awk '/EXT5V_V/ {print $2, $3}')"
echo "== throttled : $(vcgencmd get_throttled)"
