#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# frames decoded by the PS3 SPU programs on the card against FFmpeg's C decoder
# ffmpeg-check.sh <ffmpeg-card> <stream>...; on the box, under the card lock
F=$1; shift
bad=0
for s in "$@"; do
	case $s in *.m2v) idct="-idct simple";; *) idct=;; esac
	timeout 100 $F -y -hide_banner -nostdin -loglevel error -threads 1 $idct -i "$s" -f framemd5 ref.md5
	timeout -k 5 100 $F -y -hide_banner -nostdin -loglevel verbose -threads 1 -spe 4 -i "$s" -f framemd5 spe.md5 > spe.log 2>&1
	rc=$?
	# pictures FFmpeg decoded in C (weighted prediction, interlaced H.264) prove nothing
	card=$(awk '/^card: [0-9]+ jobs/ { print $4 }' spe.log)
	awk -F, -v s="$s" -v rc=$rc -v card=${card:-0} '/^#/ { next } NR == FNR { a[++n] = $6; next } { m++; d += $6 != a[m] }
		END { printf "%s: rc %d, %d of %d frames, %d differ, %d pictures on the card\n", s, rc, m, n, d, card
			exit rc || d || m != n || !n || card < n }' ref.md5 spe.md5 || bad=1
	awk '/^card:|^r[0-9]|on [0-9]+ SPEs|SPE failed|rror/' spe.log
	rm -f ref.md5 spe.md5 spe.log
done
exit $bad
