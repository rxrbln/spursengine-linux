// SPDX-License-Identifier: GPL-2.0
/*
 * Lock line atomics between SPEs, host writes into a line the SPEs update,
 * dav1d's job ring (woken by the reservation lost event), mailbox latency.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "ps3spe.hpp"

/* MEMORY_READ_WRITE: small host accesses without a bounce of the whole line */
static int poke(Buf &b, uint32_t off, const uint32_t *w, unsigned int n, uint32_t flags)
{
	uint32_t q[7 + 32] = { b.name, off, 0x200 | flags, 0, 0, 0, 4 * n };

	memcpy(q + 7, w, 4 * n);
	return Spe::cmd(b.c, 0x91, q, 7 + n, q, 2);
}

/* flags 1: the SPEs' atomic caches written back first */
static uint32_t peek(Buf &b, uint32_t off, uint32_t flags)
{
	const uint32_t q[7] = { b.name, off, 0x100 | flags, 0, 0, 0, 4 };
	uint32_t r[3] = {};

	check(Spe::cmd(b.c, 0x91, q, 7, r, 3), "memory read");
	return r[2];
}

static uint32_t dma_word(Buf &b, uint32_t off)
{
	uint8_t l[128];

	b.read(l, 128, off & ~127u);
	return spurs_be32(l + (off & 127));
}

static int counters(Card &c, Program &p, unsigned int nspe, uint32_t flags, bool host)
{
	const uint32_t count = 1000000;
	Buf b(c, 256);
	std::vector<uint8_t> zero(256);
	std::vector<Spe *> spe;
	uint32_t pokes = 0, stale = 0;
	int rc = 0;

	b.write(zero.data(), 256);
	const double t0 = now_s();

	for (unsigned int i = 0; i < nspe; i++)
		spe.push_back(new Spe(p, b.ea, count));
	while (host && !rc && peek(b, 8, flags) < nspe) {
		const uint32_t v = ++pokes;

		rc = poke(b, 4, &v, 1, flags);
		stale += !rc && peek(b, 4, flags) != v;
		if (now_s() - t0 > 10)
			break;
	}
	for (auto *s : spe) {
		s->wait();
		delete s;
	}
	const double t = now_s() - t0;
	const uint32_t dma = dma_word(b, 0), plain = peek(b, 0, 0), sum = peek(b, 0, 1), dma2 = dma_word(b, 0);

	printf("atomic: %u SPEs, %u increments, %.1f M/s; seen by DMA %u, op 0x91 %u, 0x91 with flush %u, DMA after it %u",
	       nspe, nspe * count, nspe * count / t / 1e6, dma, plain, sum, dma2);
	if (host)
		printf("; host writes to the line (flags %x): rc %d, %u writes, %u lost", flags, rc, pokes, stale);
	printf("\n");
	return sum != nspe * count || rc || stale;
}

static int ring(Card &c, Program &p, uint32_t flags)
{
	const unsigned int jobs = 1000;
	Buf b(c, 128 + 256 * 8);
	std::vector<uint8_t> zero(b.size);
	unsigned int bad = 0;
	double t = 0;

	b.write(zero.data(), b.size);
	Spe s(p, b.ea, 1ull << 32);

	for (uint32_t i = 0; i <= jobs; i++) {
		const uint32_t ent[2] = { 0, i < jobs ? i + 1 : 0 }, wr = i + 1;

		check(poke(b, 128 + 8 * (i % 256), ent, 2, flags), "ring entry");
		const double t0 = now_s();

		check(poke(b, 4, &wr, 1, flags), "ring write index");
		if (i < jobs)
			try {
				bad += s.recv(Spe::OUT_INTR, 2) != i + 1;
			} catch (const std::exception &e) {
				printf("ring: job %u, write index seen %u with flush\n", i, peek(b, 4, 1));
				throw;
			}
		t += now_s() - t0;
	}
	const struct spurs_stop st = s.wait();

	printf("ring: %u jobs, %u wrong, %.0f us per job round trip, end reason %u\n", jobs, bad, t / jobs * 1e6, st.reason);
	return bad || st.reason != SP3_STOP_APP_EXIT;
}

/* does an SPE see host writes to a line: by getllar (mode 2), by get (3); dma: data transfers */
static int see(Card &c, Program &p, unsigned int mode, uint32_t flags, bool dma)
{
	const unsigned int n = 300;
	Buf b(c, 128);
	uint8_t l[128] = {};
	unsigned int seen = 0;

	b.write(l, 128);
	Spe s(p, b.ea, (uint64_t)mode << 32);

	for (uint32_t i = 1; i <= n + 1; i++) {
		const uint32_t v = i > n ? 0xffffffff : i;

		if (dma) {
			spurs_put_be32(l + 4, v);
			b.write(l, 128);
		} else {
			check(poke(b, 4, &v, 1, flags), "poke");
		}
		try {
			seen += i <= n && s.recv(Spe::OUT_INTR, 0.05) == i;
		} catch (const std::exception &) {
		}
	}
	printf("%s sees %u of %u host writes by %s\n", mode == 2 ? "getllar" : "get", seen, n,
	       dma ? "data transfer" : flags ? "op 0x91 with flush" : "op 0x91");
	return seen != n;
}

int main(int argc, char **argv)
{
	int ret = 0;

	if (argc != 2)
		return fprintf(stderr, "atomic-test atomic_spu.elf\n"), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		Card c;
		Program p(c, argv[1]);

		for (unsigned int n = 1; n <= 4; n++)
			ret |= counters(c, p, n, 0, false);
		for (unsigned int mode = 2; mode < 4; mode++) {
			/* known: only the flushing write reaches getllar */
			see(c, p, mode, 0, true);
			see(c, p, mode, 0, false);
			ret |= see(c, p, mode, 1, false);
		}
		for (uint32_t flags = 0; flags < 2; flags++) {
			/* without the flush the host reads stale counters */
			const int bad = counters(c, p, 3, flags, true);

			ret |= flags && bad;
			/* known: host writes raise no reservation lost event, the ring sleeps */
			try {
				ring(c, p, flags);
			} catch (const std::exception &e) {
				printf("ring (flags %x): %s\n", flags, e.what());
			}
		}
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
	return ret;
}
