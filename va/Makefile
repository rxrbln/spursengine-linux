# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# spurs_drv_video.so: the VA-API driver (LIBVA_DRIVER_NAME=spurs).

CC	?= gcc
CFLAGS	?= -O2 -g
LIB	:= ../lib
override CFLAGS += -Wall -Wextra -fPIC -pthread -fvisibility=hidden -I$(LIB)/include -I../include/uapi \
	$(shell pkg-config --cflags libva)

OBJS	:= spurs_drv_video.o decode.o encode.o bitstream.o

all: spurs_drv_video.so

$(OBJS): spurs_va.h bitstream.h $(LIB)/include/spurs.h $(LIB)/include/spurs_vdec.h $(LIB)/include/spurs_venc.h

spurs_drv_video.so: $(OBJS) $(LIB)/libspurs.a
	$(CC) -shared -Wl,--no-undefined -Wl,--exclude-libs,ALL -o $@ $(OBJS) $(LIB)/libspurs.a -pthread -ldl -lm

$(LIB)/libspurs.a: FORCE
	$(MAKE) -C $(LIB) CC="$(CC)" libspurs.a

test/va-image-test: test/va-image-test.c
	$(CC) $(CFLAGS) -o $@ $< $(shell pkg-config --cflags --libs libva libva-x11 x11)

test/va-enc-test: test/va-enc-test.c
	$(CC) $(CFLAGS) -o $@ $< $(shell pkg-config --cflags --libs libva libva-x11 x11 libavcodec libavutil) -lm

test/yuvcmp: test/yuvcmp.c
	$(CC) $(CFLAGS) -Wall -o $@ $< -lm

# every picture through FFmpeg, the driver and the card simulator
check: spurs_drv_video.so test/va-image-test
	$(MAKE) -C ../sim
	test/check.sh

clean:
	rm -f *.o spurs_drv_video.so test/va-image-test test/va-enc-test test/yuvcmp

.PHONY: all check clean FORCE
