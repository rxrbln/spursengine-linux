# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# dav1d decoding AV1 on the card's SPEs. DAV1D = a dav1d 1.5.5 tree with the
# SPE patch (ps3/rsx patches/dav1d-spe.patch), PS3 = that tree's SPU compiler.

TOP	:= $(abspath ..)
O	?= $(TOP)/objs/av1
PS3	?= /home/ai/src/ps3/rsx
SPU	?= $(PS3)/objs/spu-toolchain/install/bin/spu-
SPUSYS	?= /srv/t2/build/ppc64-desktop-26.9-desktop-powerpc64-power4-linux/usr/spu
DAV1D	?= $(PS3)/objs/dav1d-src/dav1d-1.5.5
CXXFLAGS ?= -O3 -g
MESON	:= -Dspe=card -Denable_asm=false -Dbitdepths=8 -Denable_tests=false -Ddefault_library=static --buildtype=release

LIB	:= $(TOP)/lib/libspurs.a
T	:= $(TOP)/tools/ps3-spe-test
CXXALL	:= $(CXXFLAGS) -std=gnu++17 -Wall -I$(TOP)/lib/include -I$(TOP)/include/uapi -I$(T) \
	   -DBITDEPTH=8 -I$(O)/headers -I$(DAV1D) -I$(DAV1D)/include -I$(DAV1D)/include/dav1d

all: $(O)/dav1d/tools/dav1d

$(LIB): FORCE
	$(MAKE) -C $(TOP)/lib libspurs.a

# the SPU programs; make decides what changed in the dav1d tree
$(O)/spu/rc_spu: FORCE
	@mkdir -p $(O)/spu
	$(MAKE) -C $(DAV1D)/src/spe/spu O=$(O)/spu SPU_TOOLS=$(SPU) SPU_SYSROOT=$(SPUSYS) SPU_DEFS="-DSPE_RING_POLL -DSPE_CF_PACK -DSPE_LF_PACK"

# config.h for the backend, before the linking setup
$(O)/headers:
	meson setup $@ $(DAV1D) $(MESON)

$(O)/card-av1.o: card-av1.cpp $(T)/av1pack.hpp $(T)/mirror.hpp $(T)/ps3spe.hpp $(DAV1D)/src/spe/spe_card.h \
		$(DAV1D)/src/spe/ir_spe.h $(DAV1D)/src/spe/pf_spe.h $(DAV1D)/src/spe/spe_ring.h | $(O)/headers
	$(CXX) $(CXXALL) -c -o $@ $<

# built by the same make
$(O)/spu/pf_spu: $(O)/spu/rc_spu ;

$(O)/spu-images.o: spu-images.S $(O)/spu/rc_spu $(O)/spu/pf_spu
	$(CC) -I$(O)/spu -Wa,-I$(O)/spu -c -o $@ $<

# an archive: meson's own link tests do not have dav1d's symbols
$(O)/libcard-av1.a: $(O)/card-av1.o $(O)/spu-images.o
	rm -f $@
	$(AR) rcs $@ $^

$(O)/dav1d/build.ninja: | $(O)/libcard-av1.a $(LIB)
	meson setup $(O)/dav1d $(DAV1D) $(MESON) \
		-Dc_link_args="-static $(O)/libcard-av1.a $(LIB) -lstdc++ -ldl -lm -pthread"

$(O)/dav1d/tools/dav1d: $(O)/libcard-av1.a $(LIB) FORCE | $(O)/dav1d/build.ninja
	@if [ $(O)/libcard-av1.a -nt $@ ] || [ $(LIB) -nt $@ ]; then rm -f $@; fi
	ninja -C $(O)/dav1d

clean:
	rm -rf $(O)

.PHONY: all clean FORCE
