/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Unmodified PS3 (libspe2) SPU programs on the SpursEngine: the PPU side's
 * view of a context over libspurs, i.e. start with argp / envp, the SPU
 * mailboxes (runtime ops 0x98 / 0x99) and card memory instead of shared
 * main memory.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef PS3SPE_HPP
#define PS3SPE_HPP

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
#include <time.h>
#include "spurs.h"

static inline double now_s()
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

static inline void check(int ret, const std::string &what)
{
	if (ret)
		throw std::runtime_error(what + ": " + spurs_strerror(ret) + " (" + std::to_string(ret) + ")");
}

static inline void nap_us(unsigned int us)
{
	struct timespec t = { 0, (long)us * 1000 };

	nanosleep(&t, nullptr);
}

struct Card {
	struct spurs *s;

	Card()
	{
		uint32_t v[6];

		s = spurs_open(0);
		if (!s)
			throw std::runtime_error(std::string("spurs_open: ") + strerror(errno));
		check(spurs_connect_once(s), "connect");
		check(spurs_version(s, v), "version");
	}
	~Card() { spurs_close(s); }
	Card(const Card &) = delete;
};

static inline int raw_cmd(Card &c, uint16_t op, const uint32_t *w, unsigned int n, uint32_t *r, unsigned int nr)
{
	struct spurs_cmd k;
	unsigned int i;

	memset(&k, 0, sizeof(k));
	k.op = op;
	k.len = 4 * n;
	for (i = 0; i < n; i++)
		spurs_put_be32(k.data + 4 * i, w[i]);
	const int ret = spurs_cmd(c.s, &k);

	for (i = 0; i < nr; i++)
		r[i] = spurs_be32(k.data + 4 * i);
	return ret;
}

/*
 * Card memory the SPEs read and write. Lines the SPEs use with getllar /
 * putllc need poke() for host writes (data transfers do not reach the SPEs'
 * atomic caches) and have to outlive all use: a line still cached after its
 * memory was deleted corrupts the memory's next owner.
 */
struct Buf {
	Card &c;
	uint32_t name = 0, ea = 0, size;

	Buf(Card &card, size_t bytes) : c(card), size((bytes + 127) & ~127u)
	{
		check(spurs_mem_create(c.s, SP3_HOST(SP3_R | SP3_W | SP3_X) | SP3_SPE_MAPPED(SP3_R | SP3_W),
				       size, 7, &name), "mem create of " + std::to_string(bytes) + " bytes");
		check(spurs_mem_map(c.s, name, 0, size, SP3_MAP_READ | SP3_MAP_WRITE, &ea), "mem map");
	}
	~Buf()
	{
		if (ea)
			spurs_mem_unmap(c.s, ea);
		if (name)
			spurs_object_delete(c.s, name);
	}
	Buf(const Buf &) = delete;
	void write(const void *p, size_t n, uint32_t off = 0) { check(spurs_write(c.s, name, off, p, n), "write"); }
	void read(void *p, size_t n, uint32_t off = 0) { check(spurs_read(c.s, name, off, p, n), "read"); }
	/* n <= 120 words, MEMORY_READ_WRITE with the atomic caches flushed */
	void poke(uint32_t off, const uint32_t *w, unsigned int n)
	{
		uint32_t q[7 + 120] = { name, off, 0x201, 0, 0, 0, 4 * n };

		if (n > 120)
			throw std::runtime_error("poke size");
		memcpy(q + 7, w, 4 * n);
		check(raw_cmd(c, 0x91, q, 7 + n, q, 2), "memory write");
	}
	/* words as the SPEs' atomic caches have it */
	uint32_t peek(uint32_t off)
	{
		uint32_t w;

		peek(off, &w, 1);
		return w;
	}
	void peek(uint32_t off, uint32_t *w, unsigned int n)
	{
		const uint32_t q[7] = { name, off, 0x101, 0, 0, 0, 4 * n };
		uint32_t r[2 + 120];

		if (n > 120)
			throw std::runtime_error("peek size");
		check(raw_cmd(c, 0x91, q, 7, r, 2 + n), "memory read");
		memcpy(w, r + 2, 4 * n);
	}
};

struct Program {
	Card &c;
	struct spurs_program p = {};

	Program(Card &card, const char *path) : c(card) { check(spurs_program_load_file(c.s, path, &p), path); }
	Program(Card &card, const void *elf, size_t size) : c(card)
	{
		check(spurs_program_load(c.s, elf, size, &p), "program");
	}
	~Program() { spurs_program_unload(c.s, &p); }
	Program(const Program &) = delete;
};

/* an SPU thread as a libspe2 context */
struct Spe {
	enum { OUT = 4, OUT_INTR = 8, IN = 4 };
	Card &c;
	uint32_t t = 0;

	Spe(Program &p, uint64_t argp = 0, uint64_t envp = 0) : c(p.c)
	{
		const uint32_t a[12] = { 0, 1, 0, 0, (uint32_t)(argp >> 32), (uint32_t)argp, 0, 0,
					 (uint32_t)(envp >> 32), (uint32_t)envp, 0, 0 };

		check(spurs_program_run(c.s, &p.p, a, 12, &t), "run");
	}
	~Spe() { spurs_thread_delete(c.s, t); }
	Spe(const Spe &) = delete;

	static int cmd(Card &c, uint16_t op, const uint32_t *w, unsigned int n, uint32_t *r, unsigned int nr)
	{
		return raw_cmd(c, op, w, n, r, nr);
	}
	/* returns the SP3 result; wrote: accepted words */
	int mbox_write_raw(const uint32_t *w, unsigned int n, uint32_t &status, uint32_t &wrote)
	{
		uint32_t q[20] = { t, IN, 0, n }, r[2] = {};

		memcpy(q + 4, w, 4 * n);
		const int ret = cmd(c, 0x99, q, 20, r, 2);

		status = r[0];
		wrote = r[1];
		return ret;
	}
	int mbox_read_raw(uint32_t op, uint32_t *w, unsigned int max, uint32_t &status, uint32_t &n)
	{
		uint32_t q[3] = { t, op, max }, r[20] = {};
		const int ret = cmd(c, 0x98, q, 3, r, 20);

		status = r[0];
		n = r[3];
		memcpy(w, r + 4, 4 * max);
		return ret;
	}
	void send_ea(uint64_t ea)
	{
		const uint32_t w[2] = { (uint32_t)(ea >> 32), (uint32_t)ea };
		unsigned int done = 0;
		const double end = now_s() + 5;

		while (done < 2) {
			uint32_t st, n = 0;

			check(mbox_write_raw(w + done, 2 - done, st, n), "mbox write");
			done += n;
			if (done < 2) {
				if (now_s() > end)
					throw std::runtime_error("inbound mailbox stays full");
				nap_us(100);
			}
		}
	}
	uint32_t recv(uint32_t op = OUT_INTR, double timeout = 5)
	{
		const double end = now_s() + timeout;

		for (;;) {
			uint32_t w, st, n = 0;

			check(mbox_read_raw(op, &w, 1, st, n), "mbox read");
			if (n)
				return w;
			if (now_s() > end)
				throw std::runtime_error("no mailbox message in time; " + describe());
			nap_us(50);
		}
	}
	/* problem state SPU_Status, SPU_Mbox_Stat, SPU_NPC; the stop information of a stopped thread */
	std::string describe()
	{
		const uint32_t q[16] = { t, 0, 0, 3, 1, 0x4024, 0, 0, 1, 0x4014, 0, 0, 1, 0x4034, 0, 0 };
		uint32_t r[16] = {};
		char b[200];
		const int ret = cmd(c, 0x9d, q, 16, r, 16);
		int n = snprintf(b, sizeof(b), "thread %08x: rc %d, SPU status %08x, mailbox status %08x, npc %05x",
				 t, ret, r[7], r[11], r[15]);

		if (!ret && !(r[7] & 1)) {
			const struct spurs_stop st = wait();

			snprintf(b + n, sizeof(b) - n, "; stopped: reason %u status %08x npc %05x aux %08x %08x",
				 st.reason, st.spu_status, st.npc, st.aux[0], st.aux[1]);
		}
		return b;
	}
	struct spurs_stop wait()
	{
		struct spurs_stop st;

		check(spurs_thread_wait(c.s, t, &st), "thread wait");
		return st;
	}
};

#endif
