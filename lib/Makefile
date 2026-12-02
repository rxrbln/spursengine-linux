# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

CC	?= gcc
CFLAGS	?= -O2 -g
override CFLAGS += -Wall -Wextra -fPIC -pthread -Iinclude -I../include -I../include/uapi
SOVER	:= 0

OBJS	:= spurs.o spurs_vdec.o vc1.o vdec_elf.o spurs_venc.o h264_bff.o venc_elf.o
VDEC_ELF := ../spu/vdec/vdec.elf
VENC_ELF := ../spu/venc/venc.elf

all: libspurs.a libspurs.so

$(OBJS): include/spurs.h ../include/uapi/linux/spurs.h
spurs_vdec.o vc1.o: vc1.h
spurs_vdec.o: include/spurs_vdec.h ../include/spurs_vdec_proto.h
spurs_venc.o h264_bff.o: h264_bff.h
spurs_venc.o: include/spurs_venc.h ../include/spurs_venc_proto.h

vdec_elf.o: vdec_elf.S $(VDEC_ELF)
	$(CC) -c -fPIC -DVDEC_ELF='"$(VDEC_ELF)"' -o $@ vdec_elf.S

venc_elf.o: venc_elf.S $(VENC_ELF)
	$(CC) -c -fPIC -DVENC_ELF='"$(VENC_ELF)"' -o $@ venc_elf.S

$(VDEC_ELF) $(VENC_ELF): FORCE
	$(MAKE) -C ../spu

libspurs.a: $(OBJS)
	$(AR) rcs $@ $^

libspurs.so: $(OBJS)
	$(CC) -shared -Wl,-soname,libspurs.so.$(SOVER) -o $@ $^ -ldl -pthread

clean:
	rm -f *.o libspurs.a libspurs.so

.PHONY: all clean FORCE
