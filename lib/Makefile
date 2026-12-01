# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

CC	?= gcc
CFLAGS	?= -O2 -g
override CFLAGS += -Wall -Wextra -fPIC -Iinclude -I../include/uapi
SOVER	:= 0

OBJS	:= spurs.o

all: libspurs.a libspurs.so

$(OBJS): include/spurs.h ../include/uapi/linux/spurs.h

libspurs.a: $(OBJS)
	$(AR) rcs $@ $^

libspurs.so: $(OBJS)
	$(CC) -shared -Wl,-soname,libspurs.so.$(SOVER) -o $@ $^ -ldl

clean:
	rm -f *.o libspurs.a libspurs.so

.PHONY: all clean
