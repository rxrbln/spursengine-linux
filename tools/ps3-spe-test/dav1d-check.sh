#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# AV1 with the post filters by the PS3 SPU program on the card against dav1d's C
# dav1d-check.sh <dav1d-card> <stream>...; on the box, under the card lock
D=$1; shift
bad=0
for s in "$@"; do
	a=$(timeout 100 $D --threads 1 --muxer md5 -o - -i "$s" 2>/dev/null)
	b=$(timeout -k 5 100 $D --threads 1 --spe 4 --muxer md5 -o - -i "$s" 2>spe.log)
	jobs=$(awk '/^card: [0-9]+ deblocking/' spe.log)
	if [ -n "$a" ] && [ "$a" = "$b" ] && [ -n "$jobs" ]; then
		echo "$s: identical"
	else
		echo "$s: FAILED ($a / $b)"; bad=1
	fi
	awk '/^card:|rror/' spe.log
	rm -f spe.log
done
exit $bad
