// SPDX-License-Identifier: GPL-2.0
/*
 * ps3-run [-r] program: run an SPU program to its end, the exit status as
 * ours; -r: argp is a dav1d job ring holding only the end entry.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "ps3spe.hpp"

int main(int argc, char **argv)
{
	const bool ring = argc == 3 && !strcmp(argv[1], "-r");

	if (argc != 2 + ring)
		return fprintf(stderr, "ps3-run [-r] program\n"), 2;
	try {
		Card c;
		Program p(c, argv[argc - 1]);
		Buf b(c, 4096);
		const std::vector<uint8_t> z(4096);
		const uint32_t idx[32] = { 0, 1 };

		b.write(z.data(), z.size());
		b.poke(0, idx, 32);
		const double t = now_s();
		Spe s(p, ring ? b.ea : 0);
		const struct spurs_stop st = s.wait();

		printf("%s: stop reason %u status %08x npc %05x, %.2f s\n", argv[argc - 1], st.reason, st.spu_status,
		       st.npc, now_s() - t);
		return st.reason == SP3_STOP_APP_EXIT ? st.spu_status >> 16 & 0xff : 1;
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
}
