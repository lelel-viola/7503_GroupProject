#!/usr/bin/env bash
# Kill every leftover ROS node from earlier experiments, then done.
# Patterns are bracketed so the script's own command line never matches.
set +u
for pat in 'robot_bringup.launc[h].py' 'oradar_sca[n]' 'camera_nod[e]' \
           'qr_scanner/qr_nod[e]' 'serial_bas[e].py' 'lidar_watchdo[g].py' \
           'game_manage[r].launch.py' 'navigation.launc[h].py' \
           'fake_bas[e].py' 'mission_superviso[r].py' 'camera_webvie[w]' \
           'camera_calibrat[e]'; do
    pkill -TERM -f "$pat" 2>/dev/null && echo "killed $pat"
done
sleep 3
for pat in 'oradar_sca[n]' 'camera_nod[e]'; do pkill -KILL -f "$pat" 2>/dev/null; done
sleep 1
echo "== survivors:"
pgrep -af 'oradar_sca[n]|camera_nod[e]|serial_bas[e]|game_manage[r]|navigation.launc[h]' | head
echo done
