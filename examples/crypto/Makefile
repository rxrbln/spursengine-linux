# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
TOP	:= $(abspath ../..)
O	?= $(TOP)/objs/examples/crypto
SPU	?= /home/ai/src/ps3/rsx/objs/spu-toolchain/install/bin/spu-
CC	?= cc
CXX	?= c++
CFLAGS	?= -O3
SPUFLAGS ?= -O3 -Wall -Wextra -ffreestanding -fno-strict-aliasing
INC	:= -I$(TOP)/tools/ps3-spe-test -I$(TOP)/lib/include -I$(TOP)/include/uapi

SPU_SRC	:= $(addprefix spu/,main.c chacha20.c aes.c sha256.c pbkdf2.c)

all: $(O)/crypto_spu.elf $(O)/crypto-test

$(O)/crypto_spu.elf: $(SPU_SRC) spu/spu_crypto.h crypto_job.h Makefile $(TOP)/spu/spu_start.S $(TOP)/spu/spu.ld
	@mkdir -p $(O)
	$(SPU)gcc $(SPUFLAGS) -nostdlib -nostartfiles -T $(TOP)/spu/spu.ld -o $@ $(TOP)/spu/spu_start.S $(SPU_SRC) -lgcc
	$(SPU)size $@

$(O)/ref.o: ref.c ref.h Makefile
	@mkdir -p $(O)
	$(CC) $(CFLAGS) -Wall -Wextra -c -o $@ ref.c

$(O)/crypto-test: crypto-test.cpp crypto_job.h ref.h $(O)/ref.o $(TOP)/tools/ps3-spe-test/ps3spe.hpp Makefile
	$(CXX) $(CFLAGS) -Wall -Wextra -static $(INC) -o $@ crypto-test.cpp $(O)/ref.o $(TOP)/lib/libspurs.a -ldl -pthread

clean:
	rm -f $(O)/crypto_spu.elf $(O)/crypto-test $(O)/ref.o

.PHONY: all clean
