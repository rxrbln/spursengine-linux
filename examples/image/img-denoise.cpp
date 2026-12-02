// SPDX-License-Identifier: GPL-2.0
/*
 * Median and bilateral filter on the card, checked against host C.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <map>
#include "image.hpp"

/* reference: sliding histogram (Huang), replicated borders */
static void ref_median(const Image &s, Image &d, int r)
{
	const int w = s.w, h = s.h, st = s.ch, half = (2 * r + 1) * (2 * r + 1) / 2;

	for (int y = 0; y < h; y++)
		for (int c = 0; c < st; c++) {
			int hist[256] = {}, med = 0, below = 0;	/* below: samples < med */
			const auto col = [&](int x, int sign) {
				const int cx = std::min(w - 1, std::max(0, x)) * st + c;

				for (int k = -r; k <= r; k++) {
					const int v = s.row(std::min(h - 1, std::max(0, y + k)))[cx];

					hist[v] += sign;
					below += v < med ? sign : 0;
				}
			};

			for (int x = -r; x <= r; x++)
				col(x, 1);
			for (int x = 0; x < w; x++) {
				if (x)
					col(x - r - 1, -1), col(x + r, 1);
				while (below > half)
					below -= hist[--med];
				while (below + hist[med] <= half)
					below += hist[med++];
				d.row(y)[x * st + c] = med;
			}
		}
}

/* second CPU version for the timing: the SPU's selection network on blocks the compiler vectorises */
template <int R> static void net_median(const Image &s, Image &d)
{
	enum { B = 64, D = 2 * R + 1, K = D * D / 2 + 2 };
	const int n = s.bytes(), m = R * s.ch, h = s.h, st = s.ch;
	std::vector<uint8_t> pad((size_t)D * (n + 2 * m + B));
	const size_t ps = n + 2 * m + B;
	alignas(64) uint8_t a[K][B];

	const auto xchg = [&](int p, int q) {
		for (int i = 0; i < B; i++) {
			const uint8_t u = a[p][i], v = a[q][i];

			a[p][i] = u < v ? u : v;
			a[q][i] = u < v ? v : u;
		}
	};
	for (int y = 0; y < h; y++) {
		for (int i = y ? D - 1 : 0; i < D; i++) {
			if (y)
				memmove(&pad[0], &pad[ps], (D - 1) * ps);
			uint8_t *const p = &pad[i * ps];

			memcpy(p + m, s.row(std::min(h - 1, std::max(0, y + i - R))), n);
			for (int x = 0; x < m; x++)
				p[x] = p[m + x % st], p[m + n + x] = p[m + n - st + x % st];
		}
		for (int x = 0; x < n; x += B) {
			int k = K, next = K;
			const auto elem = [&](int e) { return &pad[(e / D) * ps] + x + (e % D) * st; };

			for (int i = 0; i < K; i++)
				memcpy(a[i], elem(i), B);
			for (; k > 3; k--) {
				const int hk = k / 2;

				for (int i = 0; i < hk; i++)
					xchg(i, k - 1 - i);
				if (k & 1)
					xchg(0, hk);
				for (int i = 1; i < hk; i++)
					xchg(0, i);
				for (int i = hk; i < k - 1; i++)
					xchg(i, k - 1);
				memcpy(a[0], elem(next++), B);
			}
			xchg(0, 1), xchg(1, 2), xchg(0, 1);
			memcpy(d.row(y) + x, a[1], std::min<int>(B, n - x));
		}
	}
}

struct Bilateral {
	struct Pos { int dy, dx, cls; };
	std::vector<Pos> pos;			/* the centre first */
	std::vector<std::vector<uint8_t>> lut;	/* 8-bit weight by class and difference */
	uint32_t used = 0;			/* differences with any weight */

	Bilateral(int r, double ss, double sr)
	{
		std::map<int, int> cls;

		for (int d2 = 0; d2 <= r * r; d2++)
			for (int dy = -r; dy <= r; dy++)
				for (int dx = -r; dx <= r; dx++)
					if (dx * dx + dy * dy == d2) {
						if (!cls.count(d2)) {
							const int id = lut.size();

							cls[d2] = id;
							add_class(d2, ss, sr);
						}
						pos.push_back({ dy, dx, cls[d2] });
					}
	}
	void add_class(int d2, double ss, double sr)
	{
		std::vector<uint8_t> t(256);

		for (uint32_t v = 0; v < 256; v++) {
			t[v] = (uint8_t)lrint(255 * exp(-d2 / (2 * ss * ss) - (double)v * v / (2 * sr * sr)));
			if (t[v])
				used = std::max(used, v + 1);
		}
		lut.push_back(t);
	}
	Table table() const
	{
		Table t;

		for (auto &l : lut)
			t.d.insert(t.d.end(), l.begin(), l.end());
		for (auto &p : pos)
			t.u32(p.dy), t.u32(p.dx), t.u32(p.cls), t.u32(0);
		t.align(128);
		return t;
	}
};

static void ref_bilateral(const Image &s, Image &d, const Bilateral &b, int r)
{
	const int w = s.w, h = s.h, st = s.ch, m = r * st, n = s.bytes(), D = 2 * r + 1;
	const size_t ps = n + 2 * m, nt = b.pos.size();
	std::vector<uint8_t> pad(D * ps);
	std::vector<int> off(nt);
	std::vector<const uint8_t *> lut(nt);

	for (size_t k = 0; k < nt; k++) {
		off[k] = b.pos[k].dy * (int)ps + b.pos[k].dx * st;
		lut[k] = b.lut[b.pos[k].cls].data();
	}
	for (int y = 0; y < h; y++) {
		for (int i = y ? D - 1 : 0; i < D; i++) {
			if (y)
				memmove(&pad[0], &pad[ps], (D - 1) * ps);
			uint8_t *const p = &pad[i * ps];

			memcpy(p + m, s.row(std::min(h - 1, std::max(0, y + i - r))), n);
			for (int x = 0; x < m; x++)
				p[x] = p[m + x % st], p[m + n + x] = p[m + n - st + x % st];
		}
		for (int x = 0; x < w * st; x++) {
			const uint8_t *const p = &pad[r * ps + m + x];
			const int c = *p;
			uint32_t num = 0, den = 0;

			for (size_t k = 0; k < nt; k++) {
				const int v = p[off[k]];
				const uint32_t wt = lut[k][v > c ? v - c : c - v];

				num += wt * v;
				den += wt;
			}
			d.row(y)[x] = (num + den / 2) / den;
		}
	}
}

int main(int argc, char **argv)
{
	const char *const usage = "img-denoise [options] median|bilateral\n"
		" -r radius: median 1..3 (default 2), bilateral 1..9 (default 5)\n"
		" -s spatial sigma (default radius / 2)  -S range sigma (default 25)\n" COMMON_HELP;
	Options o;
	uint32_t radius = 0;
	double ss = 0, sr = 25;
	int c, bad = 0;

	while ((c = getopt(argc, argv, COMMON_OPTS "r:s:S:")) != -1)
		if (c == 'r')
			radius = atoi(optarg);
		else if (c == 's')
			ss = atof(optarg);
		else if (c == 'S')
			sr = atof(optarg);
		else if (!o.common(c, optarg))
			return fputs(usage, stderr), 2;
	const std::string op = optind + 1 == argc ? argv[optind] : "";
	const bool med = op == "median";

	if (!radius)
		radius = med ? 2 : 5;
	if ((!med && op != "bilateral") || radius > (med ? 3u : 9u) || sr <= 0)
		return fputs(usage, stderr), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		const Image src = o.in.empty() ? test_image(o.w, o.h, o.ch) : read_pnm(o.in);
		Image ref(src.w, src.h, src.ch), net(src.w, src.h, src.ch), dst;
		const Bilateral b(radius, ss > 0 ? ss : radius / 2., sr);
		const Table tab = b.table();
		const double mpix = src.w * 1e-6 * src.h;
		img_job j = {};
		double cpu;

		j.op = med ? IMG_MEDIAN : IMG_BILATERAL;
		j.radius = radius;
		printf("%s %ux%u, %u channel(s), radius %u", op.c_str(), src.w, src.h, src.ch, radius);
		if (med) {
			const double hist = time_best(1, [&] { ref_median(src, ref, radius); });

			cpu = time_best(3, [&] {
				radius == 1 ? net_median<1>(src, net) : radius == 2 ? net_median<2>(src, net) :
					net_median<3>(src, net);
			});
			printf(": CPU histogram %.2f ms, network %.2f ms (%.1f Mpixel/s)\n", hist * 1e3, cpu * 1e3, mpix / cpu);
			if (net.differing(ref))
				throw std::runtime_error("the two CPU versions differ");
			cpu = std::min(cpu, hist);
		} else {
			j.ntaps = b.pos.size();
			j.nclass = b.lut.size();
			j.nlut = b.used;
			cpu = time_best(1, [&] { ref_bilateral(src, ref, b, radius); });
			printf(", %u taps, weights to difference %u: CPU %.2f ms (%.1f Mpixel/s)\n", j.ntaps, b.used - 1,
			       cpu * 1e3, mpix / cpu);
		}
		if (o.spes.empty() && !o.out.empty())
			write_pnm(o.out, ref);
		if (o.spes.empty())
			return bad;
		Card card;

		for (unsigned int n : o.spes) {
			Pool p(card, o.dir + "/spu_denoise.elf", n);
			Timing t;

			dst = run_stencil(p, src, j, med ? nullptr : &tab, o.limit, o.repeat, t);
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
