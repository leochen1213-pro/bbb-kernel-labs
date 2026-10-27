#!/bin/sh
# Experiment E: read in_accel_z_raw over and over while the buffer
# streams 300 scans at 100 Hz, then look for gaps in the buffer's
# timestamps (a stolen sample = one missing 10 ms step).
# usage: sh exp_e.sh        (run from /root, next to iio_generic_buffer)
DIR=$(dirname "$0")
for d in /sys/bus/iio/devices/iio:device*; do
	[ "$(cat "$d/name" 2>/dev/null)" = "leo-adxl345" ] && D=$d && break
done
[ -n "$D" ] || { echo "leo-adxl345 not found" >&2; exit 1; }
DBG=/sys/kernel/debug/leo-adxl345-$(basename "$(dirname "$(readlink -f "$D")")")
OUT=$DIR/exp_e_buffer.txt

dr0=$(cat "$DBG/dr_count")
"$DIR/iio_generic_buffer" -n leo-adxl345 -a -c 300 > "$OUT" 2>/dev/null &
sleep 1				# let the stream start

ok=0; busy=0; i=0
while [ $i -lt 300 ]; do
	if cat "$D/in_accel_z_raw" > /dev/null 2>&1; then
		ok=$((ok + 1))
	else
		busy=$((busy + 1))
	fi
	i=$((i + 1))
done
wait
dr1=$(cat "$DBG/dr_count")

echo "sysfs reads: ok=$ok busy=$busy"
echo "dr_count: +$((dr1 - dr0)) (DATA_READY interrupts that found data)"
# 4th column = timestamp in ns; a step > 15 ms means a scan is missing
grep -E '^-?[0-9.]+ ' "$OUT" | awk '
	{ t = $4; if (n++) { d = (t - p) / 1e6; if (d > 15) { gaps++; lost += int(d / 10 + 0.5) - 1 } } p = t }
	END { printf "scans: %d, gaps > 15 ms: %d, scans missing: %d\n", n, gaps, lost }'
