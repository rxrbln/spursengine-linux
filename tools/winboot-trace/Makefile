# SPDX-License-Identifier: GPL-2.0
# Copyright © 2026, René Rebe <rene@exactco.de>
#
# winboot-trace: static x86_64 binary (Unicorn 2 linked in), copied to the
# test box and run there as root.

CXX		?= g++
CXXFLAGS	?= -O2 -g
UNICORN_LIB	?= /usr/lib64/libunicorn.a

all: winboot-trace

winboot-trace: winboot-trace.cpp
	$(CXX) $(CXXFLAGS) -std=c++17 -Wall -Wextra -static -o $@ $< $(UNICORN_LIB) -pthread -lm

clean:
	rm -f winboot-trace

.PHONY: all clean
