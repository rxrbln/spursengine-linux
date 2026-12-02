// SPDX-License-Identifier: GPL-2.0
/*
 * elf-trim in out: the PT_LOADs' zero filled parts end at 0x3c000, below
 * the runtime's SPE loader; clear_start.S clears the rest.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <cstdint>
#include <cstdio>
#include <vector>

static const uint32_t LIMIT = 0x3c000;

static uint32_t get(const uint8_t *p) { return p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static void put(uint8_t *p, uint32_t v) { p[0] = v >> 24, p[1] = v >> 16, p[2] = v >> 8, p[3] = v; }

int main(int argc, char **argv)
{
	std::vector<uint8_t> e;
	FILE *f;
	int c, trimmed = 0;

	if (argc != 3 || !(f = fopen(argv[1], "rb")))
		return fprintf(stderr, "elf-trim in out\n"), 2;
	while ((c = getc(f)) != EOF)
		e.push_back(c);
	fclose(f);
	if (e.size() < 52)
		return fprintf(stderr, "no ELF\n"), 1;
	for (unsigned int i = 0, n = e[44] << 8 | e[45]; i < n; i++) {
		const size_t at = get(&e[28]) + 32 * i;

		if (at + 32 > e.size())
			return fprintf(stderr, "bad program header\n"), 1;
		uint8_t *p = &e[at];
		const uint32_t va = get(p + 8), filesz = get(p + 16), memsz = get(p + 20);

		if (get(p) != 1 || va + memsz <= LIMIT)
			continue;
		if (va + filesz > LIMIT)
			return fprintf(stderr, "initialised data above %#x\n", LIMIT), 1;
		put(p + 20, LIMIT - va);
		trimmed++;
	}
	if (!(f = fopen(argv[2], "wb")) || fwrite(e.data(), 1, e.size(), f) != e.size() || fclose(f))
		return perror(argv[2]), 1;
	printf("%s: %d segments trimmed\n", argv[2], trimmed);
	return 0;
}
