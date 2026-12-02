#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# spurs_drv_video encoding on the card: FFmpeg's h264_vaapi / mpeg2_vaapi
# encode a moving test picture with temporal noise through the driver, the
# stream is decoded with libavcodec and compared with the source; reports
# pictures, speed, bit rate and PSNR. Run in a directory holding
# spurs_drv_video.so and an FFmpeg with VA-API, the lavfi testsrc2 / noise /
# trim sources and the psnr filter; needs Xvfb. DEPTH sets -async_depth.

cd "$(dirname "$0")" || exit 1
ff=${FFMPEG:-./ffmpeg}
export LIBVA_DRIVER_NAME=spurs LIBVA_DRIVERS_PATH=$PWD DISPLAY=${DISPLAY:-:93}
${XVFB:-Xvfb} $DISPLAY -nolisten tcp > /dev/null 2>&1 &
xvfb=$!
out=enc-check.es
trap 'kill $xvfb; rm -f $out' EXIT
sleep 2
fail=0

# YUV as the encoders' colour description (DVD / HD DVD rule): BT.709 above 576 lines, BT.601 below
src() {
	[ ${1#*x} -gt 576 ] && m=bt709 || m=bt601
	echo "testsrc2=size=$1:rate=25,scale=out_color_matrix=$m,format=yuv420p,noise=alls=12:allf=t+u,trim=end_frame=$2"
}

# codec size kbit/s CBR|VBR pictures
enc() {
	case $4 in
	CBR) rc="-rc_mode CBR -b:v ${3}k" ;;
	VBR) rc="-rc_mode VBR -b:v ${3}k -maxrate $(($3 * 2))k" ;;
	esac
	[ $1 = h264 ] && fmt=h264 || fmt=mpeg2video
	t0=$(date +%s.%N)
	$ff -v error -vaapi_device $DISPLAY -f lavfi -i "$(src $2 $5)" -vf format=nv12,hwupload \
		-c:v ${1}_vaapi $rc -async_depth ${DEPTH:-8} -f $fmt -y $out 2>&1 | grep -v vaGetDriverNames
	t1=$(date +%s.%N)
	n=$($ff -v error -i $out -f framecrc - 2> /dev/null | grep -c '^0,')
	psnr=$($ff -i $out -f lavfi -i "$(src $2 $5)" -lavfi "[0:v][1:v]psnr" -f null - 2>&1 |
		sed -n 's/.*PSNR y:\([0-9.]*\).*average:\([0-9.]*\).*/\1 \2/p')
	set -- "$@" $n $(stat -c %s $out 2> /dev/null || echo 0) $t0 $t1 ${psnr:-0 0}
	rm -f $out
	awk -v c=$1 -v s=$2 -v r=$3 -v m=$4 -v want=$5 -v n=$6 -v bytes=$7 -v t0=$8 -v t1=$9 -v y=${10} \
	    -v a=${11} 'BEGIN {
		ok = n == want && y >= 30
		printf "%-5s %-9s %s %5d kbit/s: %3d/%3d pictures %6.1f/s %6d kbit/s, PSNR y %5.2f avg %5.2f dB %s\n",
		       c, s, m, r, n, want, want / (t1 - t0), n ? bytes * 8 * 25 / n / 1000 : 0, y, a,
		       ok ? "ok" : "FAIL"
		exit !ok
	}' || fail=1
}

for s in ${SIZES:-352x288 720x576 1920x1080}; do
	case $s in
	352x288) h=1000 m=2000 ;;
	720x576) h=4000 m=6000 ;;
	*) h=8000 m=15000 ;;
	esac
	for mode in CBR VBR; do
		enc h264 $s $h $mode ${PICTURES:-250}
		enc mpeg2 $s $m $mode ${PICTURES:-250}
	done
done
# shorter than the encoders' 4 pictures
for n in 1 2 3; do
	enc h264 352x288 1000 CBR $n
	enc mpeg2 352x288 2000 CBR $n
done
exit $fail
