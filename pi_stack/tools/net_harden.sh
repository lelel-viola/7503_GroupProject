#!/usr/bin/env bash
# Make the Pi's network link survive a loaded run.
#
# The link kept dying while Nav2 + camera + lidar were running, and the Pi was
# never rebooting -- it just vanished from the network (ssh dead, ping
# "Destination host unreachable", ARP entry gone).  That pattern is a WiFi link
# drop, not a brownout.  Two things cause it on this robot:
#   1. the link runs over a USB dongle (rtw88_8822bu), and the 5 V rail sags to
#      4.7 V under full load -- USB port power goes with it;
#   2. WiFi power saving parks the radio between beacons, which stalls the
#      session while the CPU is busy.
#
# This script turns power saving off, shows which radio is actually in use, and
# tells you if the onboard radio is available as a fallback.
set -eo pipefail

NM="nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device"
echo "== interfaces"
ip -br addr | cut -c1-70

echo
echo "== wifi devices"
$NM | grep -E ':wifi:' || echo "(no wifi device)"

# Pick the wifi interface that is up and carries the default route.
IFACE="$(ip route show default | awk '/^default/ {print $5}' | head -1)"
case "$IFACE" in
    wl*) ;;
    *) IFACE="$(iw dev 2>/dev/null | awk '/Interface/ {print $2; exit}')" ;;
esac
echo
echo "active interface: ${IFACE:-none}"

if [ -n "$IFACE" ]; then
    if [[ "$IFACE" == wlx* ]]; then
        echo "!! $IFACE is a USB dongle -- the onboard radio would be steadier"
    else
        echo "$IFACE looks like the onboard radio"
    fi

    sudo -S -p "" iw dev "$IFACE" set power_save off <<<"${SUDO_PASS:-dase}" 2>/dev/null \
        && echo "power_save: off (this boot)" \
        || echo "power_save: could not change (need root)"

    echo -n "power_save now: "
    iw dev "$IFACE" get power_save 2>/dev/null || echo unknown

    echo -n "link: "
    iw dev "$IFACE" link 2>/dev/null | tr '\n' ' ' | sed 's/  */ /g' || echo "not connected"
    echo
fi

# Persist it for NetworkManager so a reconnect does not turn power saving back on.
if command -v nmcli >/dev/null; then
    sudo -S -p "" tee /etc/NetworkManager/conf.d/99-wifi-powersave-off.conf >/dev/null <<'CONF' <<<"${SUDO_PASS:-dase}"
[connection]
wifi.powersave = 2
CONF
    echo "wrote /etc/NetworkManager/conf.d/99-wifi-powersave-off.conf (takes effect next reconnect)"
fi

echo
echo "If the link still drops: use Ethernet, or move the dongle to a port that is"
echo "not shared with the camera, and run pi_stack/tools/net_watch.sh next time so"
echo "the drop leaves a log."
