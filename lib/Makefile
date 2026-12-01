# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

CC	?= gcc
CFLAGS	?= -O2 -g
override CFLAGS += -Wall -Wextra -fPIC -pthread -Iinclude -I../include -I../include/uapi
SOVER	:= 0

OBJS	:= spurs.o spurs_vdec.o vdec_elf.o
VDEC_ELF := ../spu/vdec/vdec.elf

all: libspurs.a libspurs.so

$(OBJS): include/spurs.h ../include/uapi/linux/spurs.h
spurs_vdec.o: include/spurs_vdec.h ../include/spurs_vdec_proto.h

vdec_elf.o: vdec_elf.S $(VDEC_ELF)
	$(CC) -c -fPIC -DVDEC_ELF='"$(VDEC_ELF)"' -o $@ vdec_elf.S

$(VDEC_ELF): FORCE
	$(MAKE) -C ../spu

libspurs.a: $(OBJS)
	$(AR) rcs $@ $^

libspurs.so: $(OBJS)
	$(CC) -shared -Wl,-soname,libspurs.so.$(SOVER) -o $@ $^ -ldl -pthread

clean:
	rm -f *.o libspurs.a libspurs.so

.PHONY: all clean FORCE
