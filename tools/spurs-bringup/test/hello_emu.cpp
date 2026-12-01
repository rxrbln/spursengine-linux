// Run the bring-up SPU program in the SPU interpreter and check its DMA.
// Copyright © 2026, René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0
#include "spu.h"
#include <cstring>

int main(int argc, char **argv)
{
	Spu s;
	s.load(argc > 1 ? argv[1] : "hello.elf");
	const uint64_t ea = 0x10000;
	s.ea.push_back({"result", ea, std::vector<uint8_t>(4096), std::vector<uint8_t>(4096)});
	const uint32_t run[4] = {uint32_t(ea >> 32), uint32_t(ea), 4096, 0};
	for (int i = 0; i < 4; i++)
		s.sw(3, i, run[i]);
	s.call(s.sym.at("main"), {}, 0x3fff0, false);
	const uint8_t *r = s.ea[0].d.data();
	auto be = [&](int o) { return uint32_t(r[o]) << 24 | r[o + 1] << 16 | r[o + 2] << 8 | r[o + 3]; };
	printf("result \"%s\" marker %08x size %u ea %08x, %zu DMA\n", (const char *)r, be(64), be(68),
	       be(76), s.dmalog.size());
	return strcmp((const char *)r, "hello from the SpursEngine") || be(64) != 0x5350e000 ||
	       be(68) != 4096 || be(76) != uint32_t(ea);
}
