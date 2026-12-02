// SPDX-License-Identifier: GPL-2.0
/*
 * Double precision rate of the SPEs. Their double arithmetic rounds to
 * nearest with a fused multiply-add: the results have to be bit identical
 * to fma() on the host (normal numbers; special values are not tested).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "math.hpp"

extern "C" void dp_base_daxpy(double *y, const double *x, double a, size_t n);
extern "C" void dp_base_dgemm(double *c, const double *a, const double *b);

static const size_t M = 32, CHUNK = 2048;
static const double A = 0.7310585786300049;

static std::vector<double> noise(size_t n, unsigned int seed)
{
	std::mt19937_64 g(seed);
	std::vector<double> v(n);

	for (auto &x : v)
		x = ((int64_t)g() >> 11) * 0x1p-52;
	return v;
}

static void put(Buf &b, const std::vector<double> &v)
{
	std::vector<jf64> t(v.begin(), v.end());

	b.write(t.data(), t.size() * 8);
}

static std::vector<double> get(Buf &b, size_t n)
{
	std::vector<jf64> t(n);

	b.read(t.data(), n * 8);
	return std::vector<double>(t.begin(), t.end());
}

static size_t differ(const std::vector<double> &a, const std::vector<double> &b)
{
	size_t n = 0;

	for (size_t i = 0; i < a.size(); i++)
		n += !!memcmp(&a[i], &b[i], 8);
	return n;
}

static void rate(const std::vector<dp_job> &r, double flops, const char *what)
{
	const double f = flops / (r[0].h.ticks - r[0].h.wait) * DEC_HZ;

	printf("%s: %.3f GFLOPS per SPE, %.3f flops/cycle (DMA wait of %.0f us not counted)", what, f * 1e-9, f / SPE_HZ,
	       1e6 * r[0].h.wait / DEC_HZ);
}

static int local(Team<dp_job> &team)
{
	const uint32_t loops = 5000;
	auto x = noise(CHUNK, 1), y = noise(CHUNK, 2);
	Buf bx(team.c, CHUNK * 8), by(team.c, CHUNK * 8);
	dp_job j = {};
	size_t d, bad = 0;

	auto p = y;

	put(bx, x);
	put(by, y);
	j.x = bx.ea, j.y = by.ea, j.a = A, j.loops = loops, j.mode = DP_PEAK;
	rate(team.run(1, j, [](dp_job &, unsigned int) {}), 4.0 * 8 * loops, "fma on registers");
	for (uint32_t l = 0; l < loops; l++)
		for (size_t i = 0; i < 16; i++)
			p[i] = fma(A, x[i % 4], p[i]);
	bad += d = differ(p, get(by, CHUNK));
	printf(", %zu of 16 results differ from the host\n", d);
	put(by, y);
	j.mode = DP_DAXPY_LS;
	rate(team.run(1, j, [](dp_job &, unsigned int) {}), 2.0 * CHUNK * loops, "DAXPY in local store");
	for (uint32_t l = 0; l < loops; l++)
		for (size_t i = 0; i < CHUNK; i++)
			y[i] = fma(A, x[i], y[i]);
	bad += d = differ(y, get(by, CHUNK));
	printf(", %zu of %zu results differ from the host\n", d, CHUNK);

	/* a and b: the two halves of x */
	auto c = noise(M * M, 3);

	put(by, c);
	j.mode = DP_DGEMM_LS;
	rate(team.run(1, j, [](dp_job &, unsigned int) {}), 2.0 * M * M * M * loops, "DGEMM 32x32 in local store");
	for (uint32_t l = 0; l < loops; l++)
		for (size_t i = 0; i < M; i++)
			for (size_t k = 0; k < M; k++)
				for (size_t q = 0; q < M; q++)
					c[i * M + q] = fma(x[i * M + k], x[M * M + k * M + q], c[i * M + q]);
	bad += d = differ(c, get(by, M * M));
	printf(", %zu of %zu results differ from the host\n", d, M * M);
	return bad;
}

static int daxpy(Team<dp_job> &team, unsigned int nspe, size_t n, uint32_t loops)
{
	const auto x = noise(n, 4);
	auto y = noise(n, 5);
	Buf bx(team.c, n * 8), by(team.c, n * 8);
	dp_job j = {};
	double t = now_s(), w;

	put(bx, x);
	put(by, y);
	const double tup = now_s() - t;

	j.x = bx.ea, j.y = by.ea, j.a = A, j.loops = loops;
	const auto r = team.run(nspe, j, [=](dp_job &q, unsigned int i) {
		const size_t chunks = (n + CHUNK - 1) / CHUNK, a = chunks * i / nspe * CHUNK;

		q.first = std::min(a, n);
		q.n = std::min(chunks * (i + 1) / nspe * CHUNK, n) - q.first;
	});

	t = now_s();
	const auto z = get(by, n);
	const double tdown = now_s() - t, s = team.secs(r, &w);

	parallel(n, [&](size_t i) {
		for (uint32_t l = 0; l < loops; l++)
			y[i] = fma(A, x[i], y[i]);
	});
	const size_t d = differ(y, z);

	printf("DAXPY in card memory, %zu elements x %u, %u SPEs: %.2f GFLOPS, %.1f GB/s memory traffic (DMA wait %.0f%%), "
	       "by host time %.2f; up %.0f MB/s, down %.0f MB/s with byte swap; %zu results differ\n",
	       n, loops, nspe, 2e-9 * n * loops / s, 24e-9 * n * loops / s, 100 * w, 2e-9 * n * loops / team.wall,
	       16e-6 * n / tup, 8e-6 * n / tdown, d);
	return !!d;
}

static int host()
{
	for (size_t n : { CHUNK, (size_t)1 << 21 }) {
		const auto x = noise(n, 4);
		auto y = noise(n, 5);
		const int reps = (1 << 22) / n;

		printf("one host core, DAXPY of %zu elements: %.2f GFLOPS\n", n, 2e-9 * n * reps / best_of(1, [&] {
			for (int i = 0; i < reps; i++)
				dp_base_daxpy(y.data(), x.data(), A, n);
		}));
	}
	const auto a = noise(M * M, 1), b = noise(M * M, 2);
	auto c = noise(M * M, 3);

	printf("one host core, DGEMM 32x32: %.2f GFLOPS\n", 2e-9 * M * M * M * 1000 / best_of(1, [&] {
		for (int i = 0; i < 1000; i++)
			dp_base_dgemm(c.data(), a.data(), b.data());
	}));
	return 0;
}

static int card(Card &c, const std::string &elf)
{
	Team<dp_job> team(c, elf, 4);
	int bad = local(team);

	for (unsigned int k = 1; k <= 4; k *= 2)
		bad += daxpy(team, k, 1 << 21, 10);
	bad += daxpy(team, 3, 12345, 3);
	bad += daxpy(team, 4, 1, 1);
	return bad;
}

int main(int argc, char **argv)
{
	return math_main(argc, argv, "dp.elf", host, card);
}
