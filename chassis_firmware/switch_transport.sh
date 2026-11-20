#!/usr/bin/env bash
# switch_transport.sh -- flip the micro-ROS transport of this firmware between
# WiFi/UDP and the 40-pin UART, and set the WiFi / agent settings in sdkconfig.
#
# The two transports are mutually exclusive in Kconfig: only one of
# CONFIG_MICRO_ROS_ESP_NETIF_WLAN and CONFIG_MICRO_ROS_ESP_UART_TRANSPORT may be
# on, and UART mode must move the console off UART0 (GPIO43/44 carry XRCE).
#
# Usage:
#   ./switch_transport.sh status
#   ./switch_transport.sh udp  --ssid "boy next door" --pass "secret" --agent 192.168.43.51
#   ./switch_transport.sh uart
#   ./switch_transport.sh udp --agent 192.168.43.51      # keep ssid/pass as they are
#
# After switching:  idf.py build && idf.py -p /dev/ttyACM0 flash monitor
# (the ESP32-S3 USB port on the board; the 40-pin header cannot flash it)
set -euo pipefail

SDKCONFIG="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/sdkconfig"
# Git Bash hands a /c/... path to python, which cannot open it: convert first
command -v cygpath >/dev/null 2>&1 && SDKCONFIG="$(cygpath -w "$SDKCONFIG")"
[ -f "$SDKCONFIG" ] || { echo "no sdkconfig at $SDKCONFIG" >&2; exit 1; }

usage() { sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-1}"; }

mode="${1:-}"; shift || true
case "$mode" in
  status|udp|uart) ;;
  -h|--help|"") usage 0 ;;
  *) echo "unknown mode: $mode" >&2; usage 1 ;;
esac

ssid=""; pass=""; agent=""; port=""; domain=""; console="jtag"
while [ $# -gt 0 ]; do
  case "$1" in
    --ssid)   ssid="${2:?}";   shift 2 ;;
    --pass)   pass="${2:?}";   shift 2 ;;
    --agent)  agent="${2:?}";  shift 2 ;;
    --port)   port="${2:?}";   shift 2 ;;
    --domain) domain="${2:?}"; shift 2 ;;
    --console) console="${2:?}"; shift 2 ;;
    *) echo "unknown option: $1" >&2; usage 1 ;;
  esac
done
case "$console" in
  jtag|uart) ;;
  *) echo "--console must be jtag or uart" >&2; exit 1 ;;
esac
if [ "$mode" = "uart" ] && [ "$console" = "uart" ]; then
  echo "refusing: uart transport already owns UART0 (GPIO43/44); the console must move off it" >&2
  exit 1
fi

# set_key NAME VALUE  -> writes `NAME=VALUE`; value is written verbatim, so
# strings must be passed with their quotes: --agent 1.2.3.4 -> "1.2.3.4"
PY_BIN="${PY_BIN:-}"
if [ -z "$PY_BIN" ]; then
  # Windows ships a python3.exe stub that exits 9009, so test each candidate
  for cand in python3 python; do
    if command -v "$cand" >/dev/null 2>&1 && "$cand" -c 'import sys' >/dev/null 2>&1; then
      PY_BIN="$(command -v "$cand")"; break
    fi
  done
fi
[ -n "$PY_BIN" ] || { echo "no working python3 (needed to edit sdkconfig)" >&2; exit 1; }

patch() {
  SSID="$ssid" PASS="$pass" AGENT="$agent" PORT="$port" DOMAIN="$domain" MODE="$mode" \
  CONSOLE="$console" SDKCONFIG="$SDKCONFIG" "$PY_BIN" - <<'PY'
import os, re, sys

path = os.environ['SDKCONFIG']
mode = os.environ['MODE']
raw = open(path, 'rb').read()
# sdkconfig ships with CRLF; keep whatever the file already uses so a transport
# switch shows up as a three-line diff instead of a whole-file rewrite
nl = b'\r\n' if b'\r\n' in raw else b'\n'
lines = raw.decode('utf-8').splitlines()

def put(key, value):
    """set KEY=value, replacing an existing assignment or a '# KEY is not set' line"""
    global lines
    pat = re.compile(r'^\s*(?:#\s*)?' + re.escape(key) + r'(?:\s+is not set)?(?:\s*=.*)?\s*$')
    done = False
    for i, ln in enumerate(lines):
        if pat.match(ln):
            lines[i] = f'{key}={value}' if value is not None else f'# {key} is not set'
            done = True
            break
    if not done:
        lines.append(f'{key}={value}' if value is not None else f'# {key} is not set')

def get(key):
    pat = re.compile(r'^' + re.escape(key) + r'=(.*)$')
    for ln in lines:
        m = pat.match(ln)
        if m:
            return m.group(1)
    return None

if mode == 'status':
    for k in ('CONFIG_MICRO_ROS_ESP_NETIF_WLAN', 'CONFIG_MICRO_ROS_ESP_UART_TRANSPORT',
              'CONFIG_ESP_WIFI_SSID', 'CONFIG_ESP_WIFI_PASSWORD',
              'CONFIG_MICRO_ROS_AGENT_IP', 'CONFIG_MICRO_ROS_AGENT_PORT',
              'CONFIG_MICRO_ROS_DOMAIN_ID', 'CONFIG_ESP_CONSOLE_UART_DEFAULT',
              'CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG'):
        v = get(k)
        print(f'{k} = {v if v is not None else "(not set)"}')
    sys.exit(0)

if mode == 'udp':
    put('CONFIG_MICRO_ROS_ESP_NETIF_WLAN', 'y')
    put('CONFIG_MICRO_ROS_ESP_NETIF_ENET', None)
    put('CONFIG_MICRO_ROS_ESP_UART_TRANSPORT', None)
elif mode == 'uart':
    put('CONFIG_MICRO_ROS_ESP_NETIF_WLAN', None)
    put('CONFIG_MICRO_ROS_ESP_NETIF_ENET', None)
    put('CONFIG_MICRO_ROS_ESP_UART_TRANSPORT', 'y')

# the console never shares UART0 with XRCE: in uart mode GPIO43/44 carry the
# micro-ROS stream, so the console always moves to USB-Serial-JTAG there. In udp
# mode you may put the console back on UART0 (115200) if the board's USB-C bridge
# is wired to UART0 -- that is the only way to read boot logs on such boards.
if os.environ['CONSOLE'] == 'uart':
    put('CONFIG_ESP_CONSOLE_UART_DEFAULT', 'y')
    put('CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG', None)
    put('CONFIG_ESP_CONSOLE_SECONDARY_NONE', 'y')
    put('CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG', None)
    put('CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED', None)
else:
    put('CONFIG_ESP_CONSOLE_UART_DEFAULT', None)
    put('CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG', 'y')
    put('CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG', 'y')
    put('CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED', 'y')

if os.environ['SSID']:
    put('CONFIG_ESP_WIFI_SSID', '"%s"' % os.environ['SSID'])
if os.environ['PASS']:
    put('CONFIG_ESP_WIFI_PASSWORD', '"%s"' % os.environ['PASS'])
if os.environ['AGENT']:
    put('CONFIG_MICRO_ROS_AGENT_IP', '"%s"' % os.environ['AGENT'])
if os.environ['PORT']:
    put('CONFIG_MICRO_ROS_AGENT_PORT', '"%s"' % os.environ['PORT'])
if os.environ['DOMAIN']:
    put('CONFIG_MICRO_ROS_DOMAIN_ID', os.environ['DOMAIN'])

open(path, 'wb').write(nl.join(l.encode('utf-8') for l in lines) + nl)
print(f'sdkconfig patched for {mode}')
PY
}

patch
[ "$mode" = "status" ] && exit 0

case "$mode" in
  udp)
    echo "transport = WiFi/UDP; agent listens with:"
    echo "  micro_ros_agent udp4 --port ${port:-8090} -v4"
    echo "remember: ESP32-S3 is 2.4 GHz only, and the agent must run with ROS_DOMAIN_ID=${domain:-20}"
    ;;
  uart)
    echo "transport = serial (UART2, 921600, TX GPIO43 / RX GPIO44); agent listens with:"
    echo "  micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600 -v4"
    echo "the Pi needs enable_uart=1 in /boot/firmware/config.txt if you wire it to the 40-pin header"
    ;;
esac
echo
echo "now rebuild:  idf.py build && idf.py -p /dev/ttyACM0 flash monitor"
