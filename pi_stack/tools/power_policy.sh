#!/usr/bin/env bash
# Show (and optionally change) the Pi 5 power policy.
#
# A Pi 5 does not merely throttle when the 5 V rail sags -- the bootloader ships
# with POWER_OFF_ON_UNDER_VOLTAGE=1, so the board *shuts down* instead of
# limping.  That is what killed the bench runs: the rail dipped to 4.72 V under
# a ~25 W load and the Pi powered off (FIX_NOTES §35, §36).
#
#   ./power_policy.sh            # show current policy + this boot's flags
#   ./power_policy.sh off        # survive sagging (risks SD corruption)
#   ./power_policy.sh on         # back to the shipped, safe behaviour
set -eo pipefail

SUDO_PASS="${SUDO_PASS:-dase}"
as_root() { sudo -S -p "" "$@" <<<"$SUDO_PASS"; }

show() {
    echo "== this boot"
    vcgencmd get_throttled
    echo -n "rail: "
    vcgencmd pmic_read_adc | grep EXT5V | sed 's/  */ /g'
    echo "== bootloader policy"
    as_root rpi-eeprom-config | grep -iE 'POWER_OFF|PSU_MAX|WAKE_ON' || echo "(no power keys set -- defaults apply)"
}

case "${1:-show}" in
    show) show ;;
    off)
        show
        echo
        echo "!! setting POWER_OFF_ON_UNDER_VOLTAGE=0: the Pi will keep running through"
        echo "!! a sag instead of shutting down.  If the rail really collapses you get a"
        echo "!! hard reset, which can corrupt the SD card.  Fix the supply first."
        as_root rpi-eeprom-config --edit <<'EOF' || true
POWER_OFF_ON_UNDER_VOLTAGE=0
EOF
        echo "(edit the file rpi-eeprom-config opened; reboot to apply)"
        ;;
    on)
        as_root rpi-eeprom-config --edit <<'EOF' || true
POWER_OFF_ON_UNDER_VOLTAGE=1
EOF
        echo "(reboot to apply)"
        ;;
    *) echo "usage: $0 [show|off|on]"; exit 2 ;;
esac
