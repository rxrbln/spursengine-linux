# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# SPU programs for the card runtime (SPU = prefix of the SPU toolchain).

SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
SPUFLAGS := -O2 -Wall -Wextra -ffreestanding -nostdlib -nostartfiles \
	    -fno-tree-loop-distribute-patterns -Wl,--no-warn-rwx-segments -Iinclude -I../include

all: vdec/vdec.elf venc/venc.elf

vdec/vdec.elf: spu_start.S vdec/vdec.c spu.ld include/sp3.h ../include/spurs_vdec_proto.h
	$(SPU)gcc $(SPUFLAGS) -T spu.ld -o $@ spu_start.S vdec/vdec.c

venc/venc.elf: spu_start.S venc/venc.c spu.ld include/sp3.h ../include/spurs_venc_proto.h
	$(SPU)gcc $(SPUFLAGS) -T spu.ld -o $@ spu_start.S venc/venc.c

clean:
	rm -f vdec/vdec.elf venc/venc.elf

.PHONY: all clean
