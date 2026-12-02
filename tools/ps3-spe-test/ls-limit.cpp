// SPDX-License-Identifier: GPL-2.0
/*
 * The largest local store image (PT_LOAD end) the runtime's loader starts,
 * and the largest one whose start arguments arrive: args_spu with its .bss
 * grown.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "ps3spe.hpp"

static std::vector<uint8_t> load(const char *path)
{
	std::vector<uint8_t> v;
	FILE *f = fopen(path, "rb");
	uint8_t b[4096];
	size_t n;

	if (!f)
		throw std::runtime_error(path);
	while ((n = fread(b, 1, sizeof(b), f)))
		v.insert(v.end(), b, b + n);
	fclose(f);
	return v;
}

enum { FAILS, NO_ARGS, RUNS };

/* the image's last PT_LOAD ends at end */
static int runs(Card &c, std::vector<uint8_t> e, uint32_t end, struct spurs_stop &st)
{
	const uint32_t phoff = spurs_be32(&e[28]);
	const unsigned int n = e[44] << 8 | e[45];
	uint8_t *last = nullptr;
	struct spurs_program p;
	uint32_t t;

	for (unsigned int i = 0; i < n; i++)
		if (spurs_be32(&e[phoff + 32 * i]) == 1)
			last = &e[phoff + 32 * i];
	if (!last)
		throw std::runtime_error("no PT_LOAD");
	spurs_put_be32(last + 20, end - spurs_be32(last + 8));

	const uint32_t a[12] = { 0, 1, 0, 0, 0, 0x12345678, 0, 0, 0, 0x9abcdef0, 0, 0 };

	check(spurs_program_load(c.s, e.data(), e.size(), &p), "load");
	check(spurs_program_run(c.s, &p, a, 12, &t), "run");
	check(spurs_thread_wait(c.s, t, &st), "wait");
	spurs_thread_delete(c.s, t);
	spurs_program_unload(c.s, &p);
	if (st.reason != SP3_STOP_APP_EXIT)
		return FAILS;
	return st.spu_status >> 16 == 0x2000 ? RUNS : NO_ARGS;
}

int main(int argc, char **argv)
{
	if (argc != 2)
		return fprintf(stderr, "ls-limit args_spu.elf\n"), 2;
	try {
		Card c;
		const std::vector<uint8_t> e = load(argv[1]);
		struct spurs_stop st;

		if (runs(c, e, 0x10000, st) != RUNS)
			return printf("the program does not run: reason %u\n", st.reason), 1;
		for (int want = RUNS; want > FAILS; want--) {
			uint32_t ok = 0x10000, bad = 0x40000, reason = 0, npc = 0;

			while (bad - ok > 16) {
				const uint32_t mid = ((ok + bad) / 2) & ~15u;

				if (runs(c, e, mid, st) >= want)
					ok = mid;
				else
					bad = mid, reason = st.reason, npc = st.npc;
			}
			printf("%s: image end up to %05x, not %05x (reason %u npc %05x)\n",
			       want == RUNS ? "starts with its arguments" : "starts", ok, bad, reason, npc);
		}
	} catch (const std::exception &x) {
		printf("failed: %s\n", x.what());
		return 1;
	}
	return 0;
}
