#!/bin/bash
cd "$HOME/7503_GroupProject/pi_stack" || exit 1
for p in $(pgrep -f 'watch_pose.sh'); do kill "$p" 2>/dev/null; done
sleep 1
setsid nohup bash watch_pose.sh /tmp/tb_watch.log > /dev/null 2>&1 &
sleep 5
if pgrep -f 'watch_pose.sh' > /dev/null; then
    echo "watcher up -> /tmp/tb_watch.log ($(wc -l < /tmp/tb_watch.log) lines)"
    tail -n 2 /tmp/tb_watch.log
else
    echo "watcher did NOT start"
fi
