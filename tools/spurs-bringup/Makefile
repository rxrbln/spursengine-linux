# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# spurs-bringup for the host (CC, e.g. a ppc64 cross compiler for a G5),
# hello.elf with the SPU toolchain (SPU prefix).

CC	?= gcc
CFLAGS	?= -O2 -g
SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
SPUFLAGS := -O2 -Wall -ffreestanding -nostdlib -nostartfiles

all: spurs-bringup hello.elf

LIB	:= ../../lib

spurs-bringup: spurs-bringup.c $(LIB)/libspurs.a
	$(CC) $(CFLAGS) -Wall -Wextra -I$(LIB)/include -I../../include/uapi -o $@ spurs-bringup.c \
		$(LIB)/libspurs.a -ldl -pthread

$(LIB)/libspurs.a: FORCE
	$(MAKE) -C $(LIB) CC="$(CC)" libspurs.a

hello.elf: ../../spu/spu_start.S spu/hello.c ../../spu/spu.ld
	$(SPU)gcc $(SPUFLAGS) -T ../../spu/spu.ld -o $@ ../../spu/spu_start.S spu/hello.c

# run hello.elf in the SPU interpreter of the spursengine repository
SPUEMU	?= /home/ai/src/ps3/spursengine/tools/spuemu
CXX	?= g++
test: hello.elf test/hello_emu.cpp
	$(CXX) -O2 -std=c++17 -I$(SPUEMU) -o test/hello_emu test/hello_emu.cpp
	test/hello_emu hello.elf

clean:
	rm -f spurs-bringup hello.elf test/hello_emu

.PHONY: all clean test FORCE
