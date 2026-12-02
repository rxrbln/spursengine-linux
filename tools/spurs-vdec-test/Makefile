# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

CC	?= gcc
CFLAGS	?= -O2 -g
LIB	:= ../../lib
AV	:= $(shell pkg-config --cflags --libs libavcodec libavutil)

spurs-vdec-test: spurs-vdec-test.c $(LIB)/libspurs.a
	$(CC) $(CFLAGS) -Wall -Wextra -I$(LIB)/include -I../../include/uapi -o $@ spurs-vdec-test.c \
		$(LIB)/libspurs.a $(AV) -lm -ldl -pthread

$(LIB)/libspurs.a: FORCE
	$(MAKE) -C $(LIB) CC="$(CC)" libspurs.a

clean:
	rm -f spurs-vdec-test

.PHONY: clean FORCE

# every picture of synthetic streams through libspurs, vdec.elf and the card simulator
# (VC1="a.vc1 ...": Advanced Profile elementary streams too, FFmpeg has no encoder for them)
TMP	:= ../../tmp/vdec-check
SIM	:= ../../sim/libspurs-sim.so
FF	:= ffmpeg -v error -y -f lavfi
check: spurs-vdec-test
	$(MAKE) -C ../../sim
	mkdir -p $(TMP)
	$(FF) -i testsrc=size=352x288:rate=25 -frames 30 -c:v libx264 -bf 2 -g 12 -pix_fmt yuv420p $(TMP)/cif.h264
	$(FF) -i testsrc2=size=1920x1080:rate=25 -frames 8 -c:v libx264 -bf 2 -g 6 -pix_fmt yuv420p $(TMP)/hd.h264
	$(FF) -i testsrc2=size=720x576:rate=25 -frames 16 -vf setfield=tff -c:v libx264 -flags +ilme+ildct \
		-bf 2 -pix_fmt yuv420p $(TMP)/il.h264
	$(FF) -i testsrc=size=352x288:rate=25 -frames 30 -c:v mpeg2video -bf 2 -g 12 $(TMP)/cif.m2v
	$(FF) -i testsrc2=size=720x576:rate=25 -frames 16 -vf setfield=tff -c:v mpeg2video -flags +ilme+ildct \
		-bf 2 -g 8 $(TMP)/il.m2v
	$(FF) -i testsrc=size=1280x720:rate=25 -frames 10 -c:v mpeg2video -bf 2 $(TMP)/hd.m2v
	for s in cif.h264 hd.h264 il.h264 cif.m2v il.m2v hd.m2v; do \
		case $$s in *.h264) c=h264;; *) c=mpeg2;; esac; \
		echo "$$s:"; SPURS_SIM=$(abspath $(SIM)) ./spurs-vdec-test $$c $(TMP)/$$s || exit 1; \
	done
	for s in $(VC1); do \
		echo "$$s:"; SPURS_SIM=$(abspath $(SIM)) ./spurs-vdec-test vc1 $$s || exit 1; \
	done
	rm -rf $(TMP)

.PHONY: check
