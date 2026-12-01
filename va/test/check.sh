#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# spurs_drv_video through the card simulator: FFmpeg's VA-API decoding of
# synthetic MPEG-2 and H.264 streams, every picture compared with libavcodec,
# with FFmpeg's default and single threaded decoding (a client syncing right
# after the reorder delay). Needs an X display: $DISPLAY, or Xvfb.

set -e
top=$(cd "$(dirname "$0")/../.." && pwd)
tmp=$top/tmp/va-check
mkdir -p $tmp
cd $tmp

export LIBVA_DRIVER_NAME=spurs LIBVA_DRIVERS_PATH=$top/va SPURS_SIM=$top/sim/libspurs-sim.so
if [ -z "$DISPLAY" ]; then
	export DISPLAY=:93
	Xvfb $DISPLAY -nolisten tcp > xvfb.log 2>&1 &
	xvfb=$!
	trap 'kill $xvfb' EXIT
	sleep 1
fi

ff="ffmpeg -v error -y -f lavfi"
$ff -i testsrc=size=352x288:rate=25 -frames 30 -c:v libx264 -bf 2 -g 12 -pix_fmt yuv420p cif.h264
$ff -i testsrc=size=352x288:rate=25 -frames 30 -c:v libx264 -bf 0 -g 12 -pix_fmt yuv420p lowdelay.h264
$ff -i testsrc2=size=1920x1080:rate=25 -frames 8 -c:v libx264 -bf 2 -g 6 -pix_fmt yuv420p hd.h264
$ff -i testsrc2=size=720x576:rate=25 -frames 16 -vf setfield=tff -c:v libx264 -flags +ilme+ildct \
	-bf 2 -pix_fmt yuv420p il.h264
$ff -i testsrc=size=352x288:rate=25 -frames 30 -c:v libx264 -bf 3 \
	-x264-params b-adapt=0:b-pyramid=normal:cqm=jvt -g 15 -pix_fmt yuv420p pyramid.h264
$ff -i testsrc=size=352x288:rate=25 -frames 30 -c:v mpeg2video -bf 2 -g 12 cif.m2v
$ff -i testsrc2=size=720x576:rate=25 -frames 16 -vf setfield=tff -c:v mpeg2video -flags +ilme+ildct \
	-bf 2 -g 8 il.m2v
$ff -i testsrc=size=1280x720:rate=25 -frames 10 -c:v mpeg2video -bf 2 hd.m2v

$top/va/test/va-image-test

fail=0
for threads in auto 1; do
	for s in cif.h264 lowdelay.h264 hd.h264 il.h264 pyramid.h264 cif.m2v il.m2v hd.m2v; do
		ffmpeg -v error -i $s -vf format=yuv420p -f framemd5 - | grep -v '^#' | cut -d, -f6 > sw.md5
		start=$(date +%s%N)
		ffmpeg -v error -threads $threads -hwaccel vaapi -hwaccel_device $DISPLAY -i $s \
			-vf format=yuv420p -f framemd5 - 2> err.log | grep -v '^#' | cut -d, -f6 > hw.md5
		ms=$((($(date +%s%N) - start) / 1000000))
		diff=$(paste -d' ' sw.md5 hw.md5 | awk '$1 != $2' | wc -l)
		echo "threads $threads $s: $(wc -l < sw.md5) pictures, $diff differ, $ms ms"
		[ $diff = 0 ] && [ -s hw.md5 ] || fail=1
	done
done
cd $top
rm -rf $tmp
exit $fail
