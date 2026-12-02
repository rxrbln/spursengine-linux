#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# AV1 decoded by the PS3 SPU programs on the card against dav1d's C
# [LIMIT=frames] dav1d-check.sh <dav1d-card> <stream>...; on the box, under the card lock
D=$1; shift
bad=0
for s in "$@"; do
	a=$(timeout 100 $D --threads 1 ${LIMIT:+--limit $LIMIT} --muxer md5 -o - -i "$s" 2>/dev/null)
	b=$(timeout -k 5 ${TIMEOUT:-300} $D --threads 1 --spe 4 ${LIMIT:+--limit $LIMIT} --muxer md5 -o - -i "$s" 2>spe.log)
	# deblocking, stripe and intra jobs by the card, no inter block by the host
	all=$(awk '/^card: [1-9][0-9]* deblocking/ { n++ } /^card: [0-9]+ inter jobs.* [1-9][0-9]* intra/ { n++ }
		/ blocks on the SPEs, 0 on the PPU/ { n++ } END { print n }' spe.log)
	if [ -n "$a" ] && [ "$a" = "$b" ] && [ "$all" = 3 ]; then
		echo "$s: identical"
	else
		echo "$s: FAILED ($a / $b / $all)"; bad=1
	fi
	awk '/^card:|rror/' spe.log
	rm -f spe.log
done
exit $bad
