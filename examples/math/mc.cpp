// SPDX-License-Identifier: GPL-2.0
/*
 * Monte Carlo on the SPEs: the random words, the count of points for pi
 * and an option price are checked against the same generator on the host
 * and the closed form results.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "math.hpp"

extern "C" void mc_base_option(const uint32_t key[4], uint64_t block, uint64_t blocks, float s0, float k, float drift,
			       float vol, double *sum, double *sqr);
extern "C" uint64_t mc_base_pi(const uint32_t key[4], uint64_t block, uint64_t blocks);

#define TF_T uint32_t
#define TF_ROT(x, n) ((x) << (n) | (x) >> (32 - (n)))
#include "threefry.h"

static const uint32_t KEY[4] = { 0x243f6a88, 0x85a308d3, 0x13198a2e, 0x03707344 };
static const double S0 = 100, K = 105, RATE = 0.05, SIGMA = 0.2, YEARS = 1, U = 0x1p-23;
static const double DRIFT = (RATE - SIGMA * SIGMA / 2) * YEARS, VOL = SIGMA * sqrt(YEARS), DISCOUNT = exp(-RATE * YEARS);

static void block_words(uint32_t x[4], const uint32_t key[4], uint64_t block)
{
	const uint32_t ks[5] = { key[0], key[1], key[2], key[3], key[0] ^ key[1] ^ key[2] ^ key[3] ^ 0x1bd11bda };

	x[0] = block, x[1] = block >> 32, x[2] = x[3] = 0;
	threefry4x32(x, ks);
}

/* known answers of the Random123 distribution (kat_vectors, threefry4x32 20) */
static int kat()
{
	static const struct { uint32_t ctr[4], key[4], out[4]; } v[] = {
		{ { 0, 0, 0, 0 }, { 0, 0, 0, 0 }, { 0x9c6ca96a, 0xe17eae66, 0xfc10ecd4, 0x5256a7d8 } },
		{ { ~0u, ~0u, ~0u, ~0u }, { ~0u, ~0u, ~0u, ~0u }, { 0x2a881696, 0x57012287, 0xf6c7446e, 0xa16a6732 } },
		{ { 0x243f6a88, 0x85a308d3, 0x13198a2e, 0x03707344 }, { 0xa4093822, 0x299f31d0, 0x082efa98, 0xec4e6c89 },
		  { 0x59cd1dbb, 0xb8879579, 0x86b5d00c, 0xac8b6d84 } },
	};
	int bad = 0;

	for (auto &t : v) {
		const uint32_t ks[5] = { t.key[0], t.key[1], t.key[2], t.key[3],
					 t.key[0] ^ t.key[1] ^ t.key[2] ^ t.key[3] ^ 0x1bd11bda };
		uint32_t x[4];

		memcpy(x, t.ctr, 16);
		threefry4x32(x, ks);
		bad += !!memcmp(x, t.out, 16);
	}
	printf("threefry4x32-20 known answers on the host: %d of 3 wrong\n", bad);
	return bad;
}

/* Black-Scholes price of the call */
static double closed()
{
	const double d1 = (log(S0 / K) + (RATE + SIGMA * SIGMA / 2) * YEARS) / VOL, d2 = d1 - VOL;
	const auto phi = [](double x) { return erfc(-x / sqrt(2)) / 2; };

	return S0 * phi(d1) - K * DISCOUNT * phi(d2);
}

/* sum over blocks on all host cores */
template <typename T> static T host_sum(uint64_t block, uint64_t blocks, const std::function<T(uint64_t, uint64_t)> &f)
{
	const size_t parts = 64;
	std::vector<T> v(parts);
	T s = 0;

	parallel(parts, [&](size_t i) {
		const uint64_t a = blocks * i / parts, b = blocks * (i + 1) / parts;

		v[i] = f(block + a, b - a);
	});
	for (T x : v)
		s += x;
	return s;
}

/* mean payoff of the same paths in double precision with libm */
static double reference(uint64_t block, uint64_t blocks)
{
	return host_sum<double>(block, blocks, [](uint64_t b, uint64_t n) {
		double s = 0;

		for (; n--; b++) {
			uint32_t x[4];

			block_words(x, KEY, b);
			for (int p = 0; p < 4; p += 2) {
				const double r = sqrt(-2 * log((x[p] | 1) * 0x1p-32)), a = 2 * M_PI * 0x1p-32 * x[p + 1];

				s += std::max(S0 * exp(DRIFT + VOL * r * sin(a)) - K, 0.0);
				s += std::max(S0 * exp(DRIFT + VOL * r * cos(a)) - K, 0.0);
			}
		}
		return s;
	}) / (4.0 * blocks);
}

/* points of the 16-bit lattice inside the quarter circle */
static uint64_t lattice()
{
	uint64_t n = 0, y = 65535;

	for (uint64_t x = 0; x < 65536; x++) {
		while (y && x * x + y * y >= 1ull << 32)
			y--;
		n += x * x + y * y < 1ull << 32 ? y + 1 : 0;
	}
	return n;
}

/* loops of 16 words, split over the SPEs by counter range */
static std::vector<mc_job> start(Team<mc_job> &team, unsigned int n, unsigned int mode, uint64_t block, uint64_t loops)
{
	mc_job j = {};

	for (int i = 0; i < 4; i++)
		j.key[i] = KEY[i];
	j.s0 = S0, j.k = K, j.drift = DRIFT, j.vol = VOL, j.mode = mode;
	return team.run(n, j, [=](mc_job &x, unsigned int i) {
		const uint64_t a = loops * i / n & ~3ull, b = (i + 1 == n ? loops : loops * (i + 1) / n) & ~3ull;

		x.block = block + 4 * a;
		x.loops = b - a;
	});
}

struct Mean {
	double mean = 0, err = 0;
	Mean(const std::vector<mc_job> &v, double paths)
	{
		double s = 0, q = 0;

		for (auto &j : v)
			s += j.mean, q += j.sqr;
		mean = s / paths;
		err = sqrt((q / paths - mean * mean) / paths);
	}
};

static int words_test(Team<mc_job> &team)
{
	/* over a 32-bit counter carry */
	const uint64_t block = (1ull << 32) - (1 << 20), loops = 1 << 20;
	const auto r = start(team, 4, MC_WORDS, block, loops);
	int bad = 0;

	for (int k = 0; k < 4; k++) {
		uint32_t s = 0;

		for (auto &j : r)
			s += j.sum[k];
		bad += s != host_sum<uint32_t>(block, 4 * loops, [=](uint64_t b, uint64_t n) {
			uint32_t t = 0, x[4];

			for (; n--; b++) {
				block_words(x, KEY, b);
				t += x[k];
			}
			return t;
		});
	}
	printf("random words: %d of 4 sums over %lu blocks differ from the host; 4 SPEs %.0f M words/s\n", bad,
	       (unsigned long)(4 * loops), 16e-6 * loops / team.secs(r));
	return bad;
}

static int pi_test(Team<mc_job> &team)
{
	const uint64_t loops = 1 << 26, n = 16 * loops;
	const double p = lattice() * 0x1p-32;
	int bad = 0;

	for (unsigned int k = 1; k <= 4; k *= 2) {
		const uint64_t m = loops / 4 * k;
		const auto r = start(team, k, MC_PI, 0, m);
		uint64_t hits = 0;

		for (auto &j : r)
			hits += j.hits;
		printf("pi, %u SPEs: %.0f M points/s, by host time %.0f\n", k, 16e-6 * m / team.secs(r), 16e-6 * m / team.wall);
		if (k < 4) {
			continue;
		}
		const double sigma = sqrt(p * (1 - p) / n), dev = ((double)hits / n - p) / sigma;
		const uint64_t host = host_sum<uint64_t>(0, 4 * loops, [](uint64_t b, uint64_t c) {
			uint64_t h = 0;

			for (; c--; b++) {
				uint32_t x[4];

				block_words(x, KEY, b);
				for (uint32_t w : x)
					h += (uint64_t)(w >> 16) * (w >> 16) + (uint64_t)(w & 0xffff) * (w & 0xffff) < 1ull << 32;
			}
			return h;
		});

		bad = hits != host || !(fabs(dev) < 4);
		printf("pi = %.6f +- %.6f (16-bit lattice: %.6f, %.2f sigma away); hits %lu, host %lu%s\n", 4.0 * hits / n,
		       4 * sigma, 4 * p, dev, (unsigned long)hits, (unsigned long)host, bad ? " WRONG" : "");
	}
	return bad;
}

static int option_test(Team<mc_job> &team)
{
	const double exact = closed();
	uint64_t loops = 1 << 20;
	int bad;

	/*
	 * Same paths in double: the truncated single precision price is off by
	 * at most about 10 units (drift + vol z 4, exp 5, scaling 1), the
	 * summation of 64 payoffs by 20.
	 */
	const Mean few(start(team, 4, MC_OPTION, 0, loops), 16.0 * loops);
	const double ref = reference(0, 4 * loops), limit = U * (10 * S0 * exp(RATE * YEARS) + 20 * ref);

	bad = !(fabs(few.mean - ref) < limit);
	printf("option, %lu paths: mean payoff %.6f, same paths in double precision %.6f, difference %.1e (limit %.1e)%s\n",
	       (unsigned long)(16 * loops), few.mean, ref, few.mean - ref, limit, bad ? " WRONG" : "");
	for (unsigned int k = 1; k <= 4; k *= 2) {
		loops = (1ull << 25) * k;
		const auto r = start(team, k, MC_OPTION, 0, loops);
		const Mean m(r, 16.0 * loops);
		const double price = m.mean * DISCOUNT, sigma = m.err * DISCOUNT;
		const int wrong = !(fabs(price - exact) < 4 * sigma + limit);

		printf("option, %u SPEs, %.0f M paths: price %.5f +- %.5f, Black-Scholes %.5f (%.2f sigma); %.0f M paths/s, by host time %.0f%s\n",
		       k, 16e-6 * loops, price, sigma, exact, (price - exact) / sigma, 16e-6 * loops / team.secs(r),
		       16e-6 * loops / team.wall, wrong ? " WRONG" : "");
		bad += wrong;
	}
	return bad;
}

static int host()
{
	const uint64_t blocks = 1 << 22;
	double s = 0, q = 0, t;
	uint64_t hits = 0;

	t = best_of(2, [&] { mc_base_option(KEY, 0, blocks, S0, K, DRIFT, VOL, &s, &q); });
	printf("one host core, option: %.0f M paths/s, mean payoff %.6f (double precision: %.6f)\n", 4e-6 * blocks / t,
	       s / (4.0 * blocks), reference(0, blocks));
	t = best_of(2, [&] { hits = mc_base_pi(KEY, 0, blocks); });
	printf("one host core, pi: %.0f M points/s, %.6f\n", 4e-6 * blocks / t, 4.0 * hits / (4.0 * blocks));
	return 0;
}

static int card(Card &c, const std::string &elf)
{
	int bad = kat();
	Team<mc_job> team(c, elf, 4);

	bad += words_test(team);
	bad += pi_test(team);
	bad += option_test(team);
	return bad;
}

int main(int argc, char **argv)
{
	return math_main(argc, argv, "mc.elf", host, card);
}
