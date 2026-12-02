/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Host side helpers of the simulation and audio examples: big-endian job
 * data and a set of SPE threads that run one job each at the same time.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPEHOST_HPP
#define SPEHOST_HPP

#include <cmath>
#include <memory>
#include "ps3spe.hpp"

#define SPE_TICKS_PER_S	(100e6 / 6)	/* SpursEngine decrementer, 79.8e6 on a PS3 */

static inline uint32_t be(uint32_t v) { return __builtin_bswap32(v); }
static inline uint64_t be(uint64_t v) { return __builtin_bswap64(v); }
static inline float be(float f)
{
	uint32_t v;

	memcpy(&v, &f, 4);
	v = __builtin_bswap32(v);
	memcpy(&f, &v, 4);
	return f;
}

static inline void swap_words(void *d, const void *s, size_t bytes)
{
	const char *a = (const char *)s;
	char *b = (char *)d;

	for (size_t i = 0; i < bytes; i += 4) {
		uint32_t v;

		memcpy(&v, a + i, 4);
		v = __builtin_bswap32(v);
		memcpy(b + i, &v, 4);
	}
}

/* big-endian float arrays in card memory */
static inline void write_floats(Buf &b, const float *p, size_t n, uint32_t off = 0)
{
	std::vector<uint32_t> t(n);

	swap_words(t.data(), p, n * 4);
	b.write(t.data(), n * 4, off);
}

static inline void read_floats(Buf &b, float *p, size_t n, uint32_t off = 0)
{
	b.read(p, n * 4, off);
	swap_words(p, p, n * 4);
}

/* J: a job struct, a multiple of 128 bytes with the SPE's run time in ticks */
template <class J> struct Workers {
	Buf jobs;
	std::vector<std::unique_ptr<Spe>> spe;
	double wall = 0, busy = 0;	/* of the last run: host time, longest SPE time */

	static_assert(sizeof(J) % 128 == 0, "job size");
	Workers(Program &p, unsigned int n) : jobs(p.c, n * sizeof(J))
	{
		for (unsigned int i = 0; i < n; i++)
			spe.emplace_back(new Spe(p));
	}
	/* j[]: in SPU byte order */
	void run(const std::vector<J> &j, double timeout)
	{
		std::vector<J> r(j.size());

		jobs.write(j.data(), j.size() * sizeof(J));
		const double t0 = now_s();

		for (size_t i = 0; i < j.size(); i++)
			spe[i]->send_ea(jobs.ea + i * sizeof(J));
		for (size_t i = 0; i < j.size(); i++)
			if (spe[i]->recv(Spe::OUT_INTR, timeout) != 1)
				throw std::runtime_error("unexpected mailbox message");
		wall = now_s() - t0;
		jobs.read(r.data(), r.size() * sizeof(J));
		busy = 0;
		for (auto &x : r)
			busy = fmax(busy, be(x.ticks) / SPE_TICKS_PER_S);
	}
	void finish()
	{
		for (auto &s : spe)
			s->send_ea(0);
		for (auto &s : spe)
			if (s->wait().reason != SP3_STOP_APP_EXIT)
				throw std::runtime_error("SPE program did not exit normally");
		spe.clear();
	}
};

#endif
