# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# Surround audio example: host program for the test box's x86-64, SPU
# program with the SPU toolchain (SPU prefix).

ROOT	:= ../..
O	?= $(ROOT)/objs/examples/audio
LIB	:= $(ROOT)/lib
SIM	:= ../simulation
CXX	?= g++
SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
# the speed reference, for the AMD FX in the test box
REFFLAGS ?= -O3 -march=bdver1 -ffast-math
CXXFLAGS ?= -O3 -g
HOSTFLAGS := -std=c++17 -Wall -Wextra -I. -I$(SIM) -I$(LIB)/include -I$(ROOT)/include/uapi \
	-I$(ROOT)/tools/ps3-spe-test
# the card's SPE loader runs at 0x3c518 of the local store: the image must end below
LSMAX	:= 246784
# -O2: code size, the local store is nearly full
SPUFLAGS := -O2 -std=gnu11 -Wall -Wextra -ffreestanding -nostdlib -nostartfiles \
	-fno-tree-loop-distribute-patterns -I$(SIM) -T $(ROOT)/spu/spu.ld

all: $(O)/surround $(O)/surround_spu.elf

$(O)/surround: surround.cpp surround.h head.hpp wav.hpp ref.hpp $(SIM)/spehost.hpp $(O)/ref.o $(LIB)/libspurs.a \
		$(ROOT)/tools/ps3-spe-test/ps3spe.hpp
	$(CXX) $(CXXFLAGS) $(HOSTFLAGS) -static -o $@ $< $(O)/ref.o $(LIB)/libspurs.a -ldl -pthread

$(O)/ref.o: ref.cpp ref.hpp surround.h
	@mkdir -p $(O)
	$(CXX) $(REFFLAGS) $(HOSTFLAGS) -c -o $@ $<

$(O)/surround_spu.elf: surround_spu.c spu_fft.h surround.h $(SIM)/spu_job.h $(ROOT)/spu/spu_start.S $(ROOT)/spu/spu.ld
	@mkdir -p $(O)
	$(SPU)gcc $(SPUFLAGS) -o $@ $(ROOT)/spu/spu_start.S $< -lgcc
	$(SPU)size $@ | awk "{ print } NR == 2 && \$$4 > $(LSMAX) { print \"image too large\"; exit 1 }" || { rm $@; false; }

clean:
	rm -f $(O)/surround $(O)/ref.o $(O)/surround_spu.elf

.PHONY: all clean
