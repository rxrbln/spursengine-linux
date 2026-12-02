// SPDX-License-Identifier: GPL-2.0
/*
 * Batched FFT on the SPEs, checked against a double precision FFT, which
 * is itself checked against the direct DFT.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <complex>
#include "math.hpp"

extern "C" void fft_base_twiddles(float *w, unsigned int n);
extern "C" void fft_base(float *out, const float *in, float *work, const float *w, unsigned int n);

typedef std::complex<double> cd;

static cd root(uint64_t k, uint64_t n)
{
	const double a = -2 * M_PI * (double)(k % n) / n;

	return cd(cos(a), sin(a));
}

/* recursive radix-2, only for checking */
static void fft_ref(cd *y, const cd *x, size_t n, size_t s, const std::vector<cd> &w)
{
	if (n == 1) {
		y[0] = x[0];
		return;
	}
	fft_ref(y, x, n / 2, 2 * s, w);
	fft_ref(y + n / 2, x + s, n / 2, 2 * s, w);
	for (size_t k = 0; k < n / 2; k++) {
		const cd a = y[k], b = w[k * s] * y[k + n / 2];

		y[k] = a + b;
		y[k + n / 2] = a - b;
	}
}

static std::vector<cd> roots(size_t n)
{
	std::vector<cd> w(n);

	for (size_t k = 0; k < n; k++)
		w[k] = root(k, n);
	return w;
}

/* relative L2 distance of the reference to the direct DFT */
static double check_ref(size_t n)
{
	std::mt19937 g(n);
	std::normal_distribution<double> d;
	std::vector<cd> x(n), y(n);
	const auto w = roots(n);
	double e = 0, q = 0;

	for (auto &v : x)
		v = cd(d(g), d(g));
	fft_ref(y.data(), x.data(), n, 1, w);
	for (size_t k = 0; k < n; k++) {
		cd s = 0;

		for (size_t i = 0; i < n; i++)
			s += x[i] * w[i * k % n];
		e += norm(y[k] - s);
		q += norm(s);
	}
	return sqrt(e / q);
}

/* the SPE program's tables: first pass 6 vectors per 4 butterflies, then 2 vectors per butterfly */
static std::vector<float> twiddles(uint32_t n)
{
	std::vector<float> v;

	for (uint32_t p = 0; p < n / 4; p += 4)
		for (int k = 1; k < 4; k++)
			for (int c = 0; c < 2; c++)
				for (uint32_t i = p; i < p + 4; i++)
					v.push_back(c ? root(i * k, n).imag() : root(i * k, n).real());
	for (uint32_t m = n / 4; m > 4; m /= 4)
		for (uint32_t p = 0; p < m / 4; p++)
			for (int k = 1; k < 5; k++) {
				const cd w = k < 4 ? root(p * k, m) : 0;

				v.push_back(w.real());
				v.push_back(w.imag());
			}
	return v;
}

static std::vector<float> input(size_t points)
{
	std::mt19937 g(1);
	std::vector<float> v(2 * points);

	for (auto &x : v)
		x = ((int32_t)g() >> 8) * (1.0f / (1 << 23));
	return v;
}

/*
 * Largest relative L2 error of a transform. Higham's bound (Accuracy and
 * Stability of Numerical Algorithms, theorem 24.2) for a radix-2 FFT is
 * log2(n) eta, eta = mu + gamma4 (sqrt(2) + mu); with truncation u = 2^-23,
 * rounded twiddles mu <= u: eta < 6.7 u. A radix-4 pass does less
 * arithmetic than two radix-2 passes.
 */
static double error(const std::vector<float> &in, const std::vector<float> &out, size_t n)
{
	const size_t batch = in.size() / 2 / n;
	const auto w = roots(n);
	std::vector<double> e(batch);

	parallel(batch, [&](size_t b) {
		std::vector<cd> x(n), y(n);
		double s = 0, q = 0;

		for (size_t i = 0; i < n; i++)
			x[i] = cd(in[2 * (b * n + i)], in[2 * (b * n + i) + 1]);
		fft_ref(y.data(), x.data(), n, 1, w);
		for (size_t i = 0; i < n; i++) {
			s += norm(y[i] - cd(out[2 * (b * n + i)], out[2 * (b * n + i) + 1]));
			q += norm(y[i]);
		}
		e[b] = sqrt(s / q);
	});
	double m = 0;

	for (double x : e)
		m = worse(m, x);
	return m;
}

static int test(Team<fft_job> &team, uint32_t n, uint32_t batch)
{
	const size_t bytes = (size_t)n * batch * 8;
	const uint32_t reps = 20;
	const auto in = input((size_t)n * batch), tw = twiddles(n);
	std::vector<float> be(in.size()), out(in.size());
	Buf bi(team.c, bytes), bo(team.c, bytes), bt(team.c, tw.size() * 4);
	const double lg = log2(n), gf = 5e-9 * n * lg * batch * reps, limit = 6.7 * 0x1p-23 * lg;
	double t;

	std::vector<float> tbe(tw.size());

	swap32(tbe.data(), tw.data(), tw.size());
	bt.write(tbe.data(), tw.size() * 4);
	t = now_s();
	swap32(be.data(), in.data(), in.size());
	const double tswap = now_s() - t;

	t = now_s();
	bi.write(be.data(), bytes);
	const double tup = now_s() - t;

	printf("n %5u x %6u:", n, batch);
	for (unsigned int k = 1; k <= 4; k *= 2) {
		fft_job j = {};
		double w;

		j.in = bi.ea, j.out = bo.ea, j.tw = bt.ea, j.tw_bytes = tw.size() * 4;
		j.n = n, j.batch = batch, j.step = k, j.reps = reps;
		const auto r = team.run(k, j, [](fft_job &x, unsigned int s) { x.first = s; });

		if (!r[0].unit)
			return printf(" does not fit the local store\n"), 1;
		const double s = team.secs(r, &w);

		printf(" %u SPE%s %.2f GFLOPS (wait %.0f%%)", k, k > 1 ? "s" : "", gf / s, 100 * w);
		if (k == 4)
			printf(", host time %.2f GFLOPS%s", gf / team.wall, r[0].pipelined ? "" : ", single buffer");
	}
	t = now_s();
	bo.read(be.data(), bytes);
	const double tdown = now_s() - t;

	swap32(out.data(), be.data(), in.size());
	const double e = error(in, out, n);
	const int bad = !(e <= limit);

	printf("; up %.0f, down %.0f MB/s, swap %.1f ms; error %.2g (limit %.2g)%s\n", bytes / tup / 1e6, bytes / tdown / 1e6,
	       1e3 * tswap, e, limit, bad ? " WRONG" : "");
	return bad;
}

static int host()
{
	for (uint32_t n = 16; n <= 8192; n *= 2) {
		const size_t batch = (1 << 20) / n;
		const auto in = input(n * batch);
		std::vector<float> out(in.size()), work(4 * n), w(4 * n);

		fft_base_twiddles(w.data(), n);
		const double t = best_of(0.5, [&] {
			for (size_t b = 0; b < batch; b++)
				fft_base(&out[2 * n * b], &in[2 * n * b], work.data(), w.data(), n);
		});

		printf("one host core, n %5u: %.2f GFLOPS, error %.2g\n", n, 5e-9 * n * log2(n) * batch / t, error(in, out, n));
	}
	return 0;
}

static int card(Card &c, const std::string &elf)
{
	Team<fft_job> team(c, elf, 4);
	int bad = 0;

	for (size_t n = 16; n <= 4096; n *= 16) {
		const double e = check_ref(n);

		printf("reference FFT against the direct DFT in double precision, n %zu: %.2g\n", n, e);
		bad += !(e < 1e-12);
	}
	for (uint32_t n = 16; n <= 8192; n *= 2)
		bad += test(team, n, (1 << 20) / n);
	/* partial DMA units, fewer transforms than SPEs */
	bad += test(team, 64, 101);
	bad += test(team, 8192, 3);
	bad += test(team, 16, 1);
	return bad;
}

int main(int argc, char **argv)
{
	return math_main(argc, argv, "fft.elf", host, card);
}
