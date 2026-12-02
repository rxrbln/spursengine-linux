#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# AV1 on the card's SPEs against the same dav1d's C code, then the decoding speed
# check.sh <dav1d> <stream>...; on the box, under the card lock
D=$1; shift
bad=0
for s in "$@"; do
	a=$(timeout 100 $D -q --threads 1 --muxer md5 -o - -i "$s" 2>/dev/null)
	b=$(timeout -k 5 100 $D -q --threads 1 --spe 4 --muxer md5 -o - -i "$s" 2>spe.log)
	if [ -n "$a" ] && [ "$a" = "$b" ] && grep -q ' blocks on the SPEs, 0 on the PPU' spe.log &&
	   ! grep -q 'decoded on the host' spe.log; then
		r=identical
	else
		r="FAILED ($a / $b)"; bad=1
	fi
	timeout -k 5 100 $D --threads 1 --spe 4 --muxer null -o /dev/null -i "$s" 2>spe.log
	echo "$s: $r, $(tr '\r' '\n' < spe.log | awk '/^Decoded/ { f = $0 } END { sub(/.* - /, "", f); sub(/\/.*/, "", f); print f }') fps"
	grep '^av1 card' spe.log
	rm -f spe.log
done
exit $bad
