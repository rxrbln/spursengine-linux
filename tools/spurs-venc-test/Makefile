# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

CC	?= gcc
CFLAGS	?= -O2 -g
LIB	:= ../../lib
AV	:= $(shell pkg-config --cflags --libs libavcodec libavutil)

spurs-venc-test: spurs-venc-test.c $(LIB)/libspurs.a
	$(CC) $(CFLAGS) -Wall -Wextra -I$(LIB)/include -I../../include/uapi -o $@ spurs-venc-test.c \
		$(LIB)/libspurs.a $(AV) -lm -ldl -pthread

$(LIB)/libspurs.a: FORCE
	$(MAKE) -C $(LIB) CC="$(CC)" libspurs.a

clean:
	rm -f spurs-venc-test

.PHONY: clean FORCE

# on a host with the card: both codecs at CIF and 720x576, built-in pictures, average luma PSNR >= 30 dB
check: spurs-venc-test
	./spurs-venc-test -b 1000 -P 30 h264
	./spurs-venc-test -b 2000 -P 30 mpeg2
	./spurs-venc-test -s 720x576 -n 30 -b 4000 -P 30 h264
	./spurs-venc-test -s 720x576 -n 30 -b 6000 -P 30 mpeg2
	./spurs-venc-test -I -s 720x576 -n 30 -b 4000 -P 30 h264
	./spurs-venc-test -I -I -s 720x576 -n 30 -b 4000 -P 30 h264
	./spurs-venc-test -I -I -B 0 -s 720x576 -n 30 -b 6000 -P 30 h264
	./spurs-venc-test -I -s 720x576 -n 30 -b 6000 -P 30 mpeg2

.PHONY: check
