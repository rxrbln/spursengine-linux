/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Host side of the math examples: a team of SPE threads of one program
 * which take job descriptors by mailbox.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef MATH_HPP
#define MATH_HPP

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <thread>
#include "ps3spe.hpp"
#include "math_job.h"

static const double DEC_HZ = 100e6 / 6, SPE_HZ = 1.5e9;

template <typename Job> struct Team {
	Card &c;
	Program prog;
	std::vector<std::unique_ptr<Spe>> spe;
	const size_t stride = (sizeof(Job) + 127) & ~127;
	Buf mem;
	uint32_t seq = 0;
	double wall = 0;

	Team(Card &card, const std::string &elf, unsigned int n)
		: c(card), prog(card, elf.c_str()), mem(card, n * stride)
	{
		for (unsigned int i = 0; i < n; i++)
			spe.emplace_back(new Spe(prog));
	}
	~Team()
	{
		for (auto &s : spe)
			try {
				s->send_ea(0);
				s->wait();
			} catch (const std::exception &e) {
				fprintf(stderr, "SPE end: %s\n", e.what());
			}
	}
	/* one job per SPE; the jobs come back with their results */
	void run(std::vector<Job> &jobs)
	{
		for (size_t i = 0; i < jobs.size(); i++) {
			jobs[i].h.seq = ++seq;
			mem.write(&jobs[i], sizeof(Job), i * stride);
		}
		const double t0 = now_s();

		for (size_t i = 0; i < jobs.size(); i++)
			spe[i]->send_ea(mem.ea + i * stride);
		for (size_t i = 0; i < jobs.size(); i++)
			if (spe[i]->recv(Spe::OUT_INTR, 60) != jobs[i].h.seq)
				throw std::runtime_error("wrong job sequence number");
		wall = now_s() - t0;
		for (size_t i = 0; i < jobs.size(); i++)
			mem.read(&jobs[i], sizeof(Job), i * stride);
	}
	/* n copies of a job, fixed up by set(job, index) */
	std::vector<Job> run(unsigned int n, const Job &j, const std::function<void(Job &, unsigned int)> &set)
	{
		std::vector<Job> v(n, j);

		for (unsigned int i = 0; i < n; i++)
			set(v[i], i);
		run(v);
		return v;
	}
	/* seconds of the slowest SPE and its DMA wait share */
	static double secs(const std::vector<Job> &v, double *wait = nullptr)
	{
		uint32_t t = 0, w = 0;

		for (auto &j : v) {
			t = std::max<uint32_t>(t, j.h.ticks);
			w = std::max<uint32_t>(w, j.h.wait);
		}
		if (wait)
			*wait = t ? (double)w / t : 0;
		return t / DEC_HZ;
	}
};

static inline void swap32(void *dst, const void *src, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		uint32_t v;

		memcpy(&v, (const char *)src + 4 * i, 4);
		v = __builtin_bswap32(v);
		memcpy((char *)dst + 4 * i, &v, 4);
	}
}

/* the larger error, a NaN stays */
static inline double worse(double w, double e) { return e <= w || w != w ? w : e; }

/* f(i) for i < n on all host cores: checks, not measurements */
static inline void parallel(size_t n, const std::function<void(size_t)> &f)
{
	const unsigned int nt = std::max(1u, std::thread::hardware_concurrency());
	std::vector<std::thread> t;

	for (unsigned int k = 0; k < nt; k++)
		t.emplace_back([=, &f] {
			for (size_t i = k; i < n; i += nt)
				f(i);
		});
	for (auto &x : t)
		x.join();
}

/* repeats f for at least min seconds, returns the best time of one call */
static inline double best_of(double min, const std::function<void()> &f)
{
	double best = 1e30, sum = 0;

	while (sum < min) {
		const double t0 = now_s();

		f();
		const double t = now_s() - t0;

		best = std::min(best, t);
		sum += t;
	}
	return best;
}

/* usage: prog [-host] dir-of-elfs; -host runs the one-core baseline, without the card */
static inline int math_main(int argc, char **argv, const char *elf,
			    const std::function<int()> &host, const std::function<int(Card &, const std::string &)> &card)
{
	setvbuf(stdout, nullptr, _IOLBF, 0);
	if (argc == 2 && !strcmp(argv[1], "-host"))
		return host();
	if (argc > 2)
		return fprintf(stderr, "%s [-host | directory of %s]\n", argv[0], elf), 2;
	try {
		Card c;
		const int bad = card(c, std::string(argc > 1 ? argv[1] : ".") + "/" + elf);

		printf("%s\n", bad ? "FAILED" : "passed");
		return bad ? 1 : 0;
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
}

#endif
