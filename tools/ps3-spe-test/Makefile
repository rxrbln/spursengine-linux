# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# PS3 SPU programs on the card (docs/ps3-spe-code.md). PS3 = the ps3/rsx tree
# with its built SPU programs, patched FFmpeg and dav1d sources.

TOP	:= $(abspath ../..)
O	?= $(TOP)/objs/ps3-spe-test
PS3	?= /home/ai/src/ps3/rsx
SPU	?= $(PS3)/objs/spu-toolchain/install/bin/spu-
SPULIB	?= /srv/t2/build/ppc64-desktop-26.9-desktop-powerpc64-power4-linux/usr/spu/lib
FFMPEG	?= $(PS3)/objs/ffmpeg-9.0.2
FFSPU	?= $(PS3)/objs/ffmpeg-ppc64/libavcodec/spe/spu
DAV1D	?= $(PS3)/objs/dav1d-src/dav1d-1.5.5
CXXFLAGS ?= -O2 -g

LIB	:= $(TOP)/lib/libspurs.a
CXXALL	:= $(CXXFLAGS) -std=gnu++17 -Wall -I$(TOP)/lib/include -I$(TOP)/include/uapi
comma	:= ,
LIBS	:= $(LIB) -lstdc++ -ldl -lm -pthread
TOOLS	:= $(addprefix $(O)/,mbox-test atomic-test ls-limit ps3-run)

all: $(TOOLS) $(O)/atomic_spu.elf $(O)/args_spu.elf $(O)/card/h264_spu

# FFmpeg and dav1d with the SPE jobs on the card
decoders: $(O)/ffmpeg/ffmpeg $(O)/dav1d/tools/dav1d

$(TOOLS): $(O)/%: %.cpp ps3spe.hpp $(LIB)
	@mkdir -p $(O)
	$(CXX) $(CXXALL) -static -I$(PS3)/tools/spe-offload -I$(PS3)/tools/spe-wave -o $@ $< $(LIBS)

$(LIB): FORCE
	$(MAKE) -C $(TOP)/lib libspurs.a

$(O)/atomic_spu.elf: atomic_spu.c $(TOP)/spu/spu_start.S $(TOP)/spu/spu.ld
	@mkdir -p $(O)
	$(SPU)gcc -O2 -Wall -ffreestanding -nostdlib -nostartfiles -I$(DAV1D)/src/spe -T $(TOP)/spu/spu.ld \
		-o $@ $(TOP)/spu/spu_start.S atomic_spu.c

$(O)/args_spu.elf: args_spu.c args_start.S $(TOP)/spu/spu.ld
	@mkdir -p $(O)
	$(SPU)gcc -O2 -Wall -ffreestanding -nostdlib -nostartfiles -T $(TOP)/spu/spu.ld -o $@ args_start.S args_spu.c

$(O)/elf-trim: elf-trim.cpp
	@mkdir -p $(O)
	$(CXX) $(CXXFLAGS) -std=gnu++17 -Wall -o $@ $<

# the H.264 slice program relinked to end below the runtime's loader
$(O)/card/h264_spu: clear_start.S $(O)/elf-trim
	@mkdir -p $(O)/card
	$(SPU)gcc -Wl,--gc-sections -Wl,-e,clear_start -B$(SPULIB)/ -L$(SPULIB) -o $@.full clear_start.S \
		$(addprefix $(FFSPU)/,spu_main.o spu_cabac.o spu_direct.o spu_mb.o spu_dsp.o spu_qpel_simd.o \
		spu_idct_simd.o spu_tables.o)
	$(O)/elf-trim $@.full $@
	rm $@.full
	cp $(FFSPU)/h264_spu_lf $(FFSPU)/mpeg2_spu $(O)/card/

$(O)/ffmpeg-card.o: ffmpeg-card.cpp mirror.hpp ps3spe.hpp
	@mkdir -p $(O)
	$(CXX) $(CXXALL) -I$(FFMPEG)/libavcodec/spe -c -o $@ $<

$(O)/ffmpeg/config.h: $(O)/ffmpeg-card.o $(LIB)
	@mkdir -p $(O)/ffmpeg
	cd $(O)/ffmpeg && $(FFMPEG)/configure --disable-everything --disable-doc --disable-debug --disable-x86asm \
		--disable-ffplay --disable-ffprobe --disable-network --disable-autodetect \
		--enable-decoder=h264,mpeg2video,mpeg1video --enable-parser=h264,mpegvideo \
		--enable-demuxer=h264,mpegts,mpegvideo,mpegps --enable-muxer=framemd5,null,rawvideo \
		--enable-encoder=rawvideo,wrapped_avframe --enable-protocol=file,pipe \
		--enable-filter=null,format,scale,buffer,buffersink --enable-swscale \
		--extra-cflags='-DCONFIG_H264_SPE=1 -DCONFIG_H264_SPE_HOST=1' \
		--extra-ldflags='-static $(addprefix -Wl$(comma)--wrap=,ff_m2_spu_host_job ff_h264_spu_host_job \
		ff_h264_spu_lf_host_job)' --extra-libs='$(O)/ffmpeg-card.o $(LIBS)'

$(O)/ffmpeg/ffmpeg: $(O)/ffmpeg/config.h $(O)/ffmpeg-card.o $(LIB)
	rm -f $@ $@_g
	$(MAKE) -C $(O)/ffmpeg CONFIG_H264_SPE_HOST=yes ffmpeg

$(O)/dav1d/build.ninja: | $(O)/libdav1d-card.a $(LIB)
	meson setup $(O)/dav1d $(DAV1D) -Dspe=host -Denable_asm=false -Dbitdepths=8 -Denable_tests=false \
		-Ddefault_library=static --buildtype=release \
		-Dc_link_args="-static $(addprefix -Wl$(comma)--wrap=dav1d_spu_,pf_host_job ir_host_job ip_host_job) $(O)/libdav1d-card.a $(LIBS)"

$(O)/dav1d-card.o: dav1d-card.cpp av1pack.hpp mirror.hpp ps3spe.hpp | $(O)/dav1d-headers
	$(CXX) $(CXXALL) -DBITDEPTH=8 -I$(O)/dav1d-headers -I$(DAV1D) -I$(DAV1D)/include -I$(DAV1D)/include/dav1d -c -o $@ $<

# an archive: meson's own link tests do not have dav1d's symbols
$(O)/libdav1d-card.a: $(O)/dav1d-card.o
	rm -f $@
	$(AR) rcs $@ $<

# meson links against the backend while it configures: config.h from a setup without it
$(O)/dav1d-headers:
	meson setup $@ $(DAV1D) -Dspe=host -Denable_asm=false -Dbitdepths=8 -Denable_tests=false

$(O)/dav1d/tools/dav1d: $(O)/libdav1d-card.a $(LIB) | $(O)/dav1d/build.ninja
	rm -f $@
	ninja -C $(O)/dav1d

clean:
	rm -f $(TOOLS) $(O)/*.o $(O)/*.a $(O)/*.elf $(O)/elf-trim $(O)/card/h264_spu $(O)/card/h264_spu_lf $(O)/card/mpeg2_spu
	rm -rf $(O)/ffmpeg $(O)/dav1d $(O)/dav1d-headers

.PHONY: all decoders clean FORCE
