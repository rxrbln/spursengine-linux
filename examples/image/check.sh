#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# Odd sizes, borders, window and filter sizes, bands, files. Run next to the
# programs on the machine with the card; LOCK: lock file of a shared card.
run() {
	cases=$((cases + 1))
	if ${LOCK:+flock "$LOCK"} timeout -k 5 120 "$@" > check.log 2>&1; then
		echo "ok    $*"
	else
		echo "FAIL  $*"
		cat check.log
		failed=$((failed + 1))
	fi
}
# too much for the local store: a clean refusal
refuse() {
	cases=$((cases + 1))
	if ${LOCK:+flock "$LOCK"} timeout -k 5 120 "$@" 2>&1 | grep -q "does not fit the local store"; then
		echo "ok    $* (refused)"
	else
		echo "FAIL  $*: not refused"
		failed=$((failed + 1))
	fi
}
cases=0 failed=0

for g in 1x1 3x2 17x5 127x33 129x200 5001x37 20000x9; do
	for c in 1 4; do
		run ./img-filter -t 1 -g $g -c $c -n 4 blur
		run ./img-filter -t 1 -g $g -c $c -n 3 sobel
		run ./img-denoise -t 1 -g $g -c $c -n 4 median
		run ./img-denoise -t 1 -g $g -c $c -n 3 bilateral
	done
done
for r in 1 2 3 15 40; do
	run ./img-filter -t 1 -g 317x201 -n 2 -r $r blur
	run ./img-filter -t 1 -g 317x201 -n 2 -c 1 -r $r blur
done
for r in 1 3; do
	run ./img-denoise -t 1 -g 317x201 -n 2 -r $r median
done
for s in 1 5 25 40 200; do
	run ./img-denoise -t 1 -g 317x201 -n 4 -r 9 -S $s bilateral
	run ./img-denoise -t 1 -g 317x201 -n 4 -r 1 -S $s bilateral
done
for k in lanczos3 lanczos2 bicubic bilinear; do
	run ./img-scale -t 1 -g 640x360 -n 4 -k $k 1001x563
	run ./img-scale -t 1 -g 640x360 -n 4 -k $k 333x77
	run ./img-scale -t 1 -g 640x360 -n 3 -k $k 640x360
done
for s in "1x1 64x64" "2x3 333x77" "64x64 1x1" "1400x300 7x5" "300x5000 5x7" "20000x20 10000x40" "31x40 20000x20" \
	 "4096x2160 100x50"; do
	run ./img-scale -t 1 -g ${s% *} -n 4 ${s#* }
done
refuse ./img-scale -t 1 -g 5000x300 -n 1 7x5
refuse ./img-filter -t 1 -g 300x300 -n 1 -r 400 blur
# bands: less card memory than the picture needs
run ./img-filter -t 1 -m 1 -n 4 blur
run ./img-denoise -t 1 -m 0.5 -n 4 -g 700x500 bilateral
run ./img-scale -t 1 -m 4 -n 4 1280x720
run ./img-scale -t 1 -m 4 -n 4 2560x1440
# the written file is read back; the second run checks itself
for c in 1 4; do
	run ./img-scale -t 1 -g 99x55 -n 1 -o check.ppm 202x101
	run ./img-filter -t 1 -i check.ppm -n 1 -o check2.ppm blur
	run ./img-filter -t 1 -g 99x55 -c $c -n 1 -o check.pnm sobel
	run ./img-denoise -t 1 -i check.pnm -n 1 -o check2.pnm median
	run ./img-scale -t 1 -i check.pnm -n 1 64x64
done
rm -f check.log check.ppm check2.ppm check.pnm check2.pnm
echo "$cases cases, $failed failed"
[ $failed = 0 ]
