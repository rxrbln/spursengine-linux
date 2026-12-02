#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# spurs_drv_video interlaced encoding on the card with va-enc-test, which
# decodes and checks every stream. Run in a directory holding
# spurs_drv_video.so and va-enc-test; needs Xvfb.

cd "$(dirname "$0")" || exit 1
export LIBVA_DRIVER_NAME=spurs LIBVA_DRIVERS_PATH=$PWD DISPLAY=${DISPLAY:-:93}
${XVFB:-Xvfb} $DISPLAY -nolisten tcp > /dev/null 2>&1 &
xvfb=$!
trap 'kill $xvfb; rm -f il-check.log' EXIT
sleep 2
fail=0
t() {
	timeout 60 ./va-enc-test "$@" > il-check.log 2>&1 || { fail=1; echo "FAIL: $*"; }
	grep -v -e libva -e vaGetDriverNames il-check.log
}

for s in 720x480 720x576 1440x1080 1920x1080; do
	t -s $s h264 prog tff
	t -s $s h264 frame tff
	t -s $s h264 field tff
	t -s $s h264 frame bff
	t -s $s h264 field bff
	t -s $s mpeg2 prog tff
	t -s $s mpeg2 frame tff
	t -s $s mpeg2 frame bff
done
t -s 352x320 h264 field tff
t -s 352x288 mpeg2 frame bff
# clients that wait for each picture or field, streams below the encoders' 4 pictures
for d in 0 1; do
	t -n 8 -d $d h264 frame tff
	t -n 8 -d $d h264 field tff
	t -n 8 -d $d h264 field bff
	t -n 8 -d $d mpeg2 frame bff
done
for n in 1 2 5; do
	t -n $n h264 field tff
	t -n $n h264 frame bff
	t -n $n mpeg2 frame tff
done
# what the encoder firmware does not code correctly is refused
t -x -s 352x288 h264 frame tff
t -x -s 1280x720 mpeg2 frame tff
[ $fail = 0 ] && echo "all ok"
exit $fail
