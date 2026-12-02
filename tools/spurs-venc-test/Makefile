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

# on a host with the card: both codecs at CIF and 720x576, built-in pictures
check: spurs-venc-test
	./spurs-venc-test -P 30 h264
	./spurs-venc-test -P 30 mpeg2
	./spurs-venc-test -s 720x576 -n 30 -P 30 h264
	./spurs-venc-test -s 720x576 -n 30 -P 30 mpeg2

.PHONY: check
