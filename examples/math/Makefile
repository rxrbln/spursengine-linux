# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

TOP	:= ../..
O	?= $(TOP)/objs/examples/math
SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
CXX	?= g++
# the test box: AMD FX-6100 (AVX, FMA4)
ARCH	?= -march=bdver1
CXXFLAGS ?= -O3 $(ARCH) -ffp-contract=off
# only the one-core baselines may be rearranged by the compiler
BASEFLAGS ?= -O3 $(ARCH) -ffast-math
SPUFLAGS ?= -O3 -std=gnu11 -ffreestanding -Wall -Wextra -fno-strict-aliasing

PROGS	:= sgemm fft mc dp round
# with a one-core baseline in C
BASE	:= sgemm fft mc dp
CPPFLAGS += -I. -I$(TOP)/lib/include -I$(TOP)/include/uapi -I$(TOP)/tools/ps3-spe-test

all: $(PROGS:%=$(O)/%) $(PROGS:%=$(O)/%.elf)

$(BASE:%=$(O)/%): $(O)/%: $(O)/%_base.o

$(PROGS:%=$(O)/%): $(O)/%: %.cpp math.hpp math_job.h threefry.h $(TOP)/lib/libspurs.a
	@mkdir -p $(O)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -std=c++17 -Wall -Wextra -static -o $@ $< $(filter %.o,$^) $(TOP)/lib/libspurs.a -ldl -pthread

$(O)/%_base.o: %_base.c threefry.h
	@mkdir -p $(O)
	$(CC) $(BASEFLAGS) -std=gnu11 -Wall -Wextra -c -o $@ $<

# the first scheduling pass costs the hand-pipelined kernel registers
$(O)/sgemm.elf: SPUFLAGS += -fno-schedule-insns

# default spu-gcc link script (base 0, _end), own start code, no newlib
$(O)/%.elf: %_spu.c math_spu.h math_job.h threefry.h $(TOP)/spu/spu_start.S
	@mkdir -p $(O)
	$(SPU)gcc $(SPUFLAGS) -nostdlib -nostartfiles -Wl,--build-id=none -o $@ $(TOP)/spu/spu_start.S $< -lgcc
	$(SPU)size $@

clean:
	rm -f $(PROGS:%=$(O)/%) $(PROGS:%=$(O)/%.elf) $(BASE:%=$(O)/%_base.o)

.PHONY: all clean
.SECONDARY:
