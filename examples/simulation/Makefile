# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# n-body and lattice Boltzmann examples: host programs for the test box's
# x86-64, SPU programs with the SPU toolchain (SPU prefix).

ROOT	:= ../..
O	?= $(ROOT)/objs/examples/simulation
LIB	:= $(ROOT)/lib
CXX	?= g++
SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
# the speed reference, for the AMD FX in the test box
REFFLAGS ?= -O3 -march=bdver1 -ffast-math
CXXFLAGS ?= -O2 -g
HOSTFLAGS := -std=c++17 -Wall -Wextra -I$(LIB)/include -I$(ROOT)/include/uapi -I$(ROOT)/tools/ps3-spe-test
SPUFLAGS := -O3 -std=gnu11 -Wall -Wextra -ffreestanding -nostdlib -nostartfiles \
	-fno-tree-loop-distribute-patterns -T $(ROOT)/spu/spu.ld

all: $(O)/nbody $(O)/nbody_spu.elf $(O)/lbm $(O)/lbm_spu.elf

$(O)/%: %.cpp %.h spehost.hpp ref.hpp $(O)/ref.o $(LIB)/libspurs.a $(ROOT)/tools/ps3-spe-test/ps3spe.hpp
	$(CXX) $(CXXFLAGS) $(HOSTFLAGS) -static -o $@ $< $(O)/ref.o $(LIB)/libspurs.a -ldl -pthread

$(O)/ref.o: ref.cpp ref.hpp
	@mkdir -p $(O)
	$(CXX) $(REFFLAGS) $(HOSTFLAGS) -c -o $@ $<

$(O)/%_spu.elf: %_spu.c %.h spu_job.h $(ROOT)/spu/spu_start.S $(ROOT)/spu/spu.ld
	@mkdir -p $(O)
	$(SPU)gcc $(SPUFLAGS) -o $@ $(ROOT)/spu/spu_start.S $< -lgcc
	$(SPU)size $@

clean:
	rm -f $(O)/nbody $(O)/lbm $(O)/ref.o $(O)/nbody_spu.elf $(O)/lbm_spu.elf

.PHONY: all clean
