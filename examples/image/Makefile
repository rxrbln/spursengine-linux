# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>

TOP	:= ../..
O	?= $(TOP)/objs/examples/image
SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
CXX	?= g++
# also the flags of the CPU reference and baseline
CXXFLAGS ?= -O3 -march=x86-64-v2
SPUFLAGS := -O3 -std=gnu11 -Wall -Wextra -ffreestanding -nostdlib -nostartfiles -fno-strict-aliasing -fno-ipa-cp-clone
LIB	:= $(TOP)/lib

all: $(O)/img-filter $(O)/img-denoise $(O)/img-scale $(O)/spu_filter.elf $(O)/spu_denoise.elf $(O)/spu_scale.elf

$(O)/%.elf: %.c img_spu.h img_job.h $(TOP)/spu/spu.ld $(TOP)/spu/spu_start.S
	@mkdir -p $(O)
	$(SPU)gcc $(SPUFLAGS) -T $(TOP)/spu/spu.ld -o $@ $(TOP)/spu/spu_start.S $< -lgcc
	$(SPU)size $@

$(O)/%: %.cpp image.hpp img_job.h $(TOP)/tools/ps3-spe-test/ps3spe.hpp $(LIB)/libspurs.a
	@mkdir -p $(O)
	$(CXX) $(CXXFLAGS) -std=c++17 -Wall -Wextra -static -I$(TOP)/tools/ps3-spe-test -I$(LIB)/include \
		-I$(TOP)/include/uapi -o $@ $< $(LIB)/libspurs.a -ldl -pthread

clean:
	rm -rf $(O)

.PHONY: all clean
