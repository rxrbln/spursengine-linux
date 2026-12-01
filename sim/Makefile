# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# libspurs-sim.so: the card simulator (SPURS_SIM=.../libspurs-sim.so),
# SPU threads in the spuemu interpreter of the spursengine repository.

CXX	?= g++
CXXFLAGS ?= -O2 -g
SPUEMU	?= /home/ai/src/ps3/spursengine/tools/spuemu
AV	:= $(shell pkg-config --cflags --libs libavcodec libavutil)

libspurs-sim.so: spurs_sim.cpp $(SPUEMU)/spu.h ../include/uapi/linux/spurs.h
	$(CXX) $(CXXFLAGS) -std=c++17 -Wall -Wextra -Wno-unused-parameter -shared -fPIC \
		-fvisibility=hidden -pthread -I$(SPUEMU) -I../include/uapi -o $@ spurs_sim.cpp $(AV)

clean:
	rm -f libspurs-sim.so

.PHONY: clean
