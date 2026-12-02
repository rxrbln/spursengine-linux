// SPDX-License-Identifier: GPL-2.0
/*
 * SGEMM of any size on the SPEs, checked against a double precision
 * product on the host.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "math.hpp"

extern "C" void sgemm_base_tile(float *c, const float *a, const float *b);
extern "C" void sgemm_base_simple(float *c, const float *a, const float *b);

typedef Team<sgemm_job> STeam;
static const size_t T = SGEMM_TILE;

/* a row-major matrix view, optionally transposed */
struct Mat {
	const float *p;
	size_t ld;
	bool t;
	float operator()(size_t i, size_t j) const { return t ? p[j * ld + i] : p[i * ld + j]; }
};

struct Times {
	double pack = 0, transfer = 0, spe = 0, wait = 0, wall = 0;
	uint64_t bytes = 0;
};

/* block (i0, j0) of m x n elements to big-endian tiles, padded with zeros */
static void pack(std::vector<float> &v, const Mat &a, float f, size_t i0, size_t j0, size_t m, size_t n)
{
	const size_t mt = (m + T - 1) / T, nt = (n + T - 1) / T;
	float row[T];

	v.assign(mt * nt * T * T, 0);
	if (!f)
		return;
	for (size_t ti = 0; ti < mt; ti++)
		for (size_t tj = 0; tj < nt; tj++) {
			float *d = &v[(ti * nt + tj) * T * T];
			const size_t w = std::min(T, n - tj * T);

			for (size_t i = 0; i < std::min(T, m - ti * T); i++, d += T) {
				for (size_t j = 0; j < w; j++)
					row[j] = f * a(i0 + ti * T + i, j0 + tj * T + j);
				swap32(d, row, w);
			}
		}
}

static void unpack(const std::vector<float> &v, float *c, size_t ldc, size_t m, size_t n)
{
	const size_t nt = (n + T - 1) / T;

	for (size_t i = 0; i < m; i++)
		for (size_t j = 0; j < n; j += T)
			swap32(c + i * ldc + j, &v[(i / T * nt + j / T) * T * T + i % T * T], std::min(T, n - j));
}

/* C = alpha op(A) op(B) + beta C, row-major; blocks of up to bs^2 elements on the card at a time */
static void sgemm(STeam &team, unsigned int nspe, size_t m, size_t n, size_t k, float alpha, const Mat &a,
		  const Mat &b, float beta, float *c, size_t ldc, Times &tm, size_t bs = 2048)
{
	const auto span = [=](size_t x) { return (std::min(x, bs) + T - 1) / T * T; };
	Buf ba(team.c, span(m) * span(k) * 4), bb(team.c, span(k) * span(n) * 4), bc(team.c, span(m) * span(n) * 4);
	std::vector<float> v;
	size_t la = SIZE_MAX, lb = SIZE_MAX;
	double t;
	const auto up = [&](Buf &d) {
		tm.pack += now_s() - t, t = now_s();
		d.write(v.data(), v.size() * 4);
		tm.transfer += now_s() - t, t = now_s();
		tm.bytes += v.size() * 4;
	};

	for (size_t i = 0; i < m; i += bs)
		for (size_t j = 0; j < n; j += bs) {
			const size_t mb = std::min(bs, m - i), nb = std::min(bs, n - j);
			sgemm_job job = {};

			t = now_s();
			pack(v, Mat { c, ldc, false }, beta, i, j, mb, nb);
			up(bc);
			for (size_t l = 0; l < k; l += bs) {
				const size_t kb = std::min(bs, k - l);

				if (la != i * k + l) {
					pack(v, a, alpha, i, l, mb, kb);
					up(ba);
					la = i * k + l;
				}
				if (lb != l * n + j) {
					pack(v, b, 1, l, j, kb, nb);
					up(bb);
					lb = l * n + j;
				}
				job.a = ba.ea, job.b = bb.ea, job.c = bc.ea;
				job.mt = (mb + T - 1) / T, job.nt = (nb + T - 1) / T, job.kt = (kb + T - 1) / T;
				job.step = nspe;
				const auto r = team.run(nspe, job, [](sgemm_job &x, unsigned int s) { x.first = s; });
				double w;

				tm.spe += team.secs(r, &w);
				tm.wait = std::max(tm.wait, w);
				tm.wall += team.wall;
				t = now_s();
			}
			v.resize((mb + T - 1) / T * ((nb + T - 1) / T) * T * T);
			bc.read(v.data(), v.size() * 4);
			tm.transfer += now_s() - t, t = now_s();
			tm.bytes += v.size() * 4;
			unpack(v, c + i * ldc + j, ldc, mb, nb);
			tm.pack += now_s() - t;
		}
}

static std::vector<float> noise(size_t n, unsigned int seed)
{
	std::mt19937 g(seed);
	std::vector<float> v(n);

	for (auto &x : v)
		x = ((int32_t)g() >> 8) * (1.0f / (1 << 23));
	return v;
}

/*
 * Largest error in units of 2^-23 (|alpha| |A| |B| + |beta C|). Each of the
 * k truncating fma, the alpha and beta scaling add at most one unit.
 */
static double error(size_t m, size_t n, size_t k, double alpha, const Mat &a, const Mat &b, double beta,
		    const std::vector<float> &c0, const std::vector<float> &c)
{
	std::vector<double> worst(m, 0);

	parallel(m, [&](size_t i) {
		std::vector<double> s(n), q(n);

		for (size_t j = 0; j < n; j++)
			s[j] = beta * c0[i * n + j], q[j] = fabs(s[j]);
		for (size_t l = 0; l < k; l++) {
			const double x = alpha * a(i, l);

			for (size_t j = 0; j < n; j++) {
				const double y = x * b(l, j);

				s[j] += y;
				q[j] += fabs(y);
			}
		}
		for (size_t j = 0; j < n; j++) {
			worst[i] = worse(worst[i], fabs(c[i * n + j] - s[j]) / std::max(q[j] * 0x1p-23, 1e-30));
		}
	});
	for (double w : worst)
		worst[0] = worse(worst[0], w);
	return worst[0];
}

static int test(STeam &team, unsigned int nspe, size_t m, size_t n, size_t k, float alpha, float beta, bool ta, bool tb,
		size_t bs)
{
	const auto a = noise(m * k, 1), b = noise(k * n, 2), c0 = noise(m * n, 3);
	auto c = c0;
	const Mat ma { a.data(), ta ? m : k, ta }, mb { b.data(), tb ? k : n, tb };
	Times t;

	sgemm(team, nspe, m, n, k, alpha, ma, mb, beta, c.data(), n, t, bs);
	const double e = error(m, n, k, alpha, ma, mb, beta, c0, c), gf = 2e-9 * m * n * k;
	const int bad = !(e <= k + 2);

	printf("%4zux%zux%zu%s%s alpha %g beta %g, %u SPEs: %.2f GFLOPS on the SPEs (DMA wait %.0f%%), %.2f by host time; "
	       "transfers %.1f ms (%.0f MB/s), packing %.1f ms, total %.2f GFLOPS; error %.2f (limit %zu)%s\n",
	       m, n, k, ta ? " A^T" : "", tb ? " B^T" : "", alpha, beta, nspe, gf / t.spe, 100 * t.wait, gf / t.wall,
	       1e3 * t.transfer, t.bytes / t.transfer / 1e6, 1e3 * t.pack, gf / (t.wall + t.transfer + t.pack), e, k + 2,
	       bad ? " WRONG" : "");
	return bad;
}

static int host()
{
	for (auto f : { sgemm_base_simple, sgemm_base_tile }) {
		const size_t n = 1024, nt = n / T;
		auto a = noise(n * n, 1), b = noise(n * n, 2), c = noise(n * n, 3);
		const double t = best_of(2, [&] {
			for (size_t i = 0; i < nt; i++)
				for (size_t j = 0; j < nt; j++)
					for (size_t k = 0; k < nt; k++)
						f(&c[(i * nt + j) * T * T], &a[(i * nt + k) * T * T], &b[(k * nt + j) * T * T]);
		});

		printf("one host core, %s, 1024^3 in tiles: %.2f GFLOPS\n",
		       f == sgemm_base_simple ? "i-k-j loops" : "4x16 register blocks", 2e-9 * n * n * n / t);
	}
	return 0;
}

static int card(Card &c, const std::string &elf)
{
	STeam team(c, elf, 4);
	sgemm_job j = {};
	int bad = 0;

	j.loops = 20000;
	const auto r = team.run(1, j, [](sgemm_job &, unsigned int) {});
	const double cyc = team.secs(r) * SPE_HZ / 20000;

	printf("kernel in local store: %.0f cycles per 64x64x64 tile, %.2f flops/cycle (%.1f%% of 8), %.2f GFLOPS per SPE at 1.5 GHz\n",
	       cyc, 2.0 * T * T * T / cyc, 100 * 2.0 * T * T * T / cyc / 8, 2.0 * T * T * T / cyc * 1.5);
	for (unsigned int n = 1; n <= 4; n *= 2)
		bad += test(team, n, 1024, 1024, 1024, 1, 1, false, false, 2048);
	bad += test(team, 4, 2048, 2048, 2048, 1, 1, false, false, 2048);
	bad += test(team, 4, 1, 1, 1, 1, 1, false, false, 2048);
	bad += test(team, 3, 65, 130, 7, 2, 0, false, true, 2048);
	bad += test(team, 4, 333, 777, 501, -0.3f, 0.7f, true, false, 2048);
	/* more than one block in every direction */
	bad += test(team, 4, 700, 600, 900, 1, 0.5f, true, true, 256);
	return bad;
}

int main(int argc, char **argv)
{
	return math_main(argc, argv, "sgemm.elf", host, card);
}
