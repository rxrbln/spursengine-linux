#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# spurs_drv_video on the card: each stream decoded by FFmpeg in software and
# through VA-API, compared picture by picture. Run in a directory holding
# spurs_drv_video.so, yuvcmp, an FFmpeg with VA-API and the streams
# (name.WxH.h264 / .m2v / .vc1); needs Xvfb. H.264 and VC-1 are bit-exact, MPEG-2
# differs within IDCT tolerance.

cd "$(dirname "$0")" || exit 1
ff=${FFMPEG:-./ffmpeg}
export LIBVA_DRIVER_NAME=spurs LIBVA_DRIVERS_PATH=$PWD DISPLAY=${DISPLAY:-:93}
${XVFB:-Xvfb} $DISPLAY -nolisten tcp > /dev/null 2>&1 &
xvfb=$!
trap 'kill $xvfb; rm -f sw.yuv hw.yuv' EXIT
sleep 2
vainfo 2>&1 | grep -e Driver -e VAProfile
for s in ${STREAMS:-*.h264 *.m2v *.vc1}; do
	[ -e "$s" ] || continue
	geo=$(echo $s | sed 's/^[^.]*\.\([0-9]*\)x\([0-9]*\)\..*/\1 \2/')
	$ff -v error -y -i $s -f rawvideo -pix_fmt yuv420p sw.yuv
	$ff -v error -y ${THREADS:+-threads $THREADS} -hwaccel vaapi -hwaccel_device $DISPLAY -i $s \
		-f rawvideo -pix_fmt yuv420p hw.yuv 2>&1 | grep -v vaGetDriverNames
	printf "%s: " $s
	./yuvcmp $geo hw.yuv sw.yuv
done
