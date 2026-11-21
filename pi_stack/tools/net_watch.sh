#!/usr/bin/env bash
# Log the network link every 2 s so a drop leaves evidence behind.
# Writes ~/dase7503/logs/net.log -- the last lines before the link dies tell you
# whether the radio deauthenticated, the USB device reset, or the interface kept
# its address (in which case the problem is upstream: hotspot / ARP).
set -eo pipefail

LOG="$HOME/dase7503/logs/net.log"
mkdir -p "$(dirname "$LOG")"

IFACE="$(ip route show default | awk '/^default/ {print $5}' | head -1)"
if [ -z "$IFACE" ]; then
    IFACE="$(iw dev 2>/dev/null | awk '/Interface/ {print $2; exit}')"
fi
echo "net_watch: interface ${IFACE:-unknown} -> $LOG"

while true; do
    ts="$(date +%H:%M:%S)"
    state="$(cat "/sys/class/net/$IFACE/operstate" 2>/dev/null || echo none)"
    addr="$(ip -4 -br addr show "$IFACE" 2>/dev/null | awk '{print $3}')"
    link="$(iw dev "$IFACE" link 2>/dev/null | awk '/signal|SSID/ {printf "%s %s ", $1, $2}')"
    evt="$(dmesg 2>/dev/null | grep -iE "rtw_8822bu|usb .*disconnect|brcmfmac.*(deauth|disconnect)" | tail -1 | cut -c1-90)"
    printf '%s %-7s %-18s %s %s\n' "$ts" "$state" "${addr:-no-ip}" "$link" "$evt" >> "$LOG"
    sleep 2
done
