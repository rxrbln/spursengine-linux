// SPDX-License-Identifier: GPL-2.0
/*
 * Gaussian blur and Sobel edges on the card, checked against host C.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "image.hpp"

/* 2.14 bit half kernel, whole kernel sums to 16384 */
static std::vector<int> gauss(uint32_t r, double sigma)
{
	std::vector<double> g(r + 1);
	std::vector<int> w(r + 1);
	double sum = 0;
	int left = 16384;

	for (uint32_t k = 0; k <= r; k++) {
		g[k] = exp(-(double)k * k / (2 * sigma * sigma));
		sum += k ? 2 * g[k] : g[k];
	}
	for (uint32_t k = r; k; k--) {
		w[k] = (int)lrint(g[k] / sum * 16384);
		left -= 2 * w[k];
	}
	w[0] = left;
	return w;
}

/* reference: one row at a time, columns then rows, replicated borders */
static void ref_blur(const Image &s, Image &d, const std::vector<int> &w)
{
	const int r = w.size() - 1, n = s.bytes(), m = r * s.ch, h = s.h, st = s.ch;
	std::vector<int> acc(n);
	std::vector<int16_t> t(n + 2 * m);

	for (int y = 0; y < h; y++) {
		const uint8_t *const c = s.row(y);
		int16_t *const p = t.data() + m;

		for (int x = 0; x < n; x++)
			acc[x] = 128 + w[0] * c[x];
		for (int k = 1; k <= r; k++) {
			const uint8_t *const a = s.row(std::max(0, y - k)), *const b = s.row(std::min(h - 1, y + k));
			const int wk = w[k];

			for (int x = 0; x < n; x++)
				acc[x] += wk * (a[x] + b[x]);
		}
		for (int x = 0; x < n; x++)
			p[x] = acc[x] >> 8;
		for (int x = 0; x < m; x++) {
			p[-1 - x] = p[st - 1 - x % st];
			p[n + x] = p[n - st + x % st];
		}
		for (int x = 0; x < n; x++)
			acc[x] = (1 << 19) + w[0] * p[x];
		for (int k = 1; k <= r; k++) {
			const int wk = w[k], o = k * st;

			for (int x = 0; x < n; x++)
				acc[x] += wk * (p[x - o] + p[x + o]);
		}
		uint8_t *const q = d.row(y);

		for (int x = 0; x < n; x++)
			q[x] = acc[x] >> 20;
	}
}

static void ref_sobel(const Image &s, Image &d)
{
	const int n = s.bytes(), st = s.ch, h = s.h;

	for (int y = 0; y < h; y++) {
		const uint8_t *const a = s.row(std::max(0, y - 1)), *const b = s.row(y), *const c = s.row(std::min(h - 1, y + 1));
		uint8_t *const q = d.row(y);
		const auto px = [&](int x, int l, int r) {
			const int gx = a[r] + 2 * b[r] + c[r] - a[l] - 2 * b[l] - c[l];
			const int gy = c[l] + 2 * c[x] + c[r] - a[l] - 2 * a[x] - a[r];

			q[x] = std::min(255, abs(gx) + abs(gy));
		};

		for (int x = st; x < n - st; x++)
			px(x, x - st, x + st);
		for (int x = 0; x < st; x++) {
			px(x, x, std::min(x + st, n - st + x));
			px(n - st + x, std::max(n - 2 * st + x, x), n - st + x);
		}
	}
}

int main(int argc, char **argv)
{
	const char *const usage = "img-filter [options] blur|sobel\n"
		" -r blur radius in pixels (default 8)  -s sigma (default radius / 2.5)\n" COMMON_HELP;
	Options o;
	uint32_t radius = 8;
	double sigma = 0;
	int c, bad = 0;

	while ((c = getopt(argc, argv, COMMON_OPTS "r:s:")) != -1)
		if (c == 'r')
			radius = atoi(optarg);
		else if (c == 's')
			sigma = atof(optarg);
		else if (!o.common(c, optarg))
			return fputs(usage, stderr), 2;
	const std::string op = optind + 1 == argc ? argv[optind] : "";

	if ((op != "blur" && op != "sobel") || !radius || radius > 4096)
		return fputs(usage, stderr), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		const Image src = o.in.empty() ? test_image(o.w, o.h, o.ch) : read_pnm(o.in);
		Image ref(src.w, src.h, src.ch), dst;
		const std::vector<int> w = gauss(radius, sigma > 0 ? sigma : radius / 2.5);
		img_job j = {};
		Table tab;

		j.op = op == "blur" ? IMG_BLUR : IMG_SOBEL;
		j.radius = op == "blur" ? radius : 1;
		for (int v : w)
			tab.s16(v);
		tab.align(128);
		const double cpu = time_best(3, [&] {
			if (op == "blur")
				ref_blur(src, ref, w);
			else
				ref_sobel(src, ref);
		});
		const double mpix = src.w * 1e-6 * src.h;

		printf("%s %ux%u, %u channel(s), radius %u: CPU %.2f ms (%.1f Mpixel/s)\n", op.c_str(), src.w, src.h,
		       src.ch, j.radius, cpu * 1e3, mpix / cpu);
		if (o.spes.empty() && !o.out.empty())
			write_pnm(o.out, ref);
		if (o.spes.empty())
			return bad;
		Card card;

		for (unsigned int n : o.spes) {
			Pool p(card, o.dir + "/spu_filter.elf", n);
			Timing t;

			dst = run_stencil(p, src, j, &tab, o.limit, o.repeat, t);
			p.finish();
			const size_t e = dst.differing(ref);

			bad |= e != 0;
			report(n, t, cpu, mpix, e ? std::to_string(e) + " bytes WRONG" : "bit exact");
		}
		if (!o.out.empty())
			write_pnm(o.out, dst);
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
	return bad;
}
