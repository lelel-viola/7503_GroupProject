#!/usr/bin/env bash
# Is the 5 V regulator the bottleneck, or is it the wiring?
#
# Loads all four cores for 60 s with the motors idle and samples EXT5V the whole
# time.  Motors idle means the only thing pulling current is the Pi itself, so:
#
#   rail stays >= 4.90 V  -> the regulator is fine, the drops you saw came from
#                            the motors/servo sharing the same rail
#   rail sags < 4.80 V    -> the 5 V stage cannot carry the Pi alone
#
# Run it with the robot on blocks and nothing else running.
set -eo pipefail

SECS="${1:-60}"
OUT="$HOME/dase7503/logs/cpuload.csv"
mkdir -p "$(dirname "$OUT")"

echo "t,ext5v,load1" > "$OUT"
echo "loading $SECS s on $(nproc) cores ..."

for _ in $(seq 1 "$(nproc)"); do
    ( end=$((SECONDS + SECS)); while [ "$SECONDS" -lt "$end" ]; do :; done ) &
done
LOADERS="$(jobs -p)"

t0=$SECONDS
while [ $((SECONDS - t0)) -lt $SECS ]; do
    v="$(vcgencmd pmic_read_adc | sed -n 's/.*EXT5V_V.*=\([0-9.]*\)V/\1/p')"
    l="$(cut -d' ' -f1 /proc/loadavg)"
    echo "$((SECONDS - t0)),$v,$l" >> "$OUT"
    sleep 0.5
done

wait $LOADERS 2>/dev/null || true

python3 - "$OUT" <<'PY'
import sys, statistics
rows = [l.strip().split(',') for l in open(sys.argv[1])][1:]
v = [float(r[1]) for r in rows if r[1]]
print('samples %d  rail min %.3f  median %.3f  max %.3f' % (len(v), min(v), statistics.median(v), max(v)))
print('verdict: ' + ('5 V stage cannot carry the Pi on its own' if min(v) < 4.80 else 'regulator holds the Pi; look at wiring / motor load'))
PY
echo "logged to $OUT"
