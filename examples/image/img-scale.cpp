// SPDX-License-Identifier: GPL-2.0
/*
 * Lanczos / bicubic scaling of RGBA8 pictures on the card, checked bit by bit
 * against integer host C and within a computed limit against double precision.
 * The four channels are scaled alike (opaque or premultiplied alpha).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "image.hpp"

struct Kernel {
	const char *name;
	double support;
	double (*f)(double);
};

static double sinc(double x) { return x == 0 ? 1 : sin(M_PI * x) / (M_PI * x); }

static const Kernel kernels[] = {
	{ "lanczos3", 3, [](double x) { return fabs(x) < 3 ? sinc(x) * sinc(x / 3) : 0; } },
	{ "lanczos2", 2, [](double x) { return fabs(x) < 2 ? sinc(x) * sinc(x / 2) : 0; } },
	{ "bicubic", 2, [](double x) {	/* Catmull-Rom */
		x = fabs(x);
		return x < 1 ? (1.5 * x - 2.5) * x * x + 1 : x < 2 ? ((-.5 * x + 2.5) * x - 4) * x + 2 : 0;
	} },
	{ "bilinear", 1, [](double x) { return std::max(0., 1 - fabs(x)); } },
};

/* one dimension: first source pixel and weights of every output pixel */
struct Axis {
	uint32_t n, taps;
	std::vector<uint32_t> start;
	std::vector<double> w;		/* n x taps, exact */
	std::vector<int16_t> q;		/* 2.14 bit, sum 16384 */
	double err = 0, gain = 0;	/* largest sum of |q - w|, of |w| */

	/* even: start at even pixels with an even count, for the SPU's two pixels per vector */
	Axis(const Kernel &k, uint32_t src, uint32_t dst, bool even) : n(dst), start(dst)
	{
		const double ratio = (double)src / dst, sc = std::max(1., ratio), sup = k.support * sc;

		taps = std::min<uint32_t>(src, (uint32_t)floor(2 * sup) + 1);
		taps = even ? (taps + 2) & ~1u : taps;
		w.resize((size_t)n * taps);
		q.resize((size_t)n * taps);
		for (uint32_t i = 0; i < n; i++) {
			const double c = (i + .5) * ratio - .5;
			const int lo = (int)ceil(c - sup), hi = (int)floor(c + sup), last = src - 1;
			const int first = std::min(last, std::max(0, lo));
			double *const d = &w[(size_t)i * taps], sum = 0, e = 0, g = 0;
			int left = 16384, big = 0;

			start[i] = even ? first & ~1 : std::min<int>(first, src - taps);
			for (int p = lo; p <= hi; p++) {
				const double v = k.f((p - c) / sc);

				d[std::min(last, std::max(0, p)) - start[i]] += v;
				sum += v;
			}
			for (uint32_t t = 0; t < taps; t++) {
				d[t] /= sum;
				q[(size_t)i * taps + t] = lrint(d[t] * 16384);
				left -= q[(size_t)i * taps + t];
				big = fabs(d[t]) > fabs(d[big]) ? t : big;
			}
			q[(size_t)i * taps + big] += left;
			for (uint32_t t = 0; t < taps; t++) {
				e += fabs(q[(size_t)i * taps + t] / 16384. - d[t]);
				g += fabs(d[t]);
			}
			err = std::max(err, e);
			gain = std::max(gain, g);
		}
	}
	Table table(uint32_t pad_to) const
	{
		Table t;

		for (uint32_t i = 0; i < (n + pad_to - 1) / pad_to * pad_to; i++) {
			t.u32(start[std::min(i, n - 1)]);
			t.align(16);
			for (uint32_t k = 0; k < taps; k++)
				t.s16(i < n ? q[(size_t)i * taps + k] : 0);
			t.align(16);
		}
		t.align(128);
		return t;
	}
};

static void ref_scale(const Image &s, Image &d, const Axis &ax, const Axis &ay)
{
	const int n = s.bytes();
	std::vector<int> acc(n);
	std::vector<int16_t> t(n + 4 * ax.taps);

	for (uint32_t y = 0; y < d.h; y++) {
		const int16_t *const wy = &ay.q[(size_t)y * ay.taps];

		std::fill(acc.begin(), acc.end(), 128);
		for (uint32_t k = 0; k < ay.taps; k++) {
			const uint8_t *const r = s.row(ay.start[y] + k);
			const int w = wy[k];

			for (int x = 0; x < n; x++)
				acc[x] += w * r[x];
		}
		for (int x = 0; x < n; x++)
			t[x] = acc[x] >> 8;
		for (uint32_t x = 0; x < d.w; x++) {
			const int16_t *const wx = &ax.q[(size_t)x * ax.taps], *const p = &t[ax.start[x] * 4];
			int r = 1 << 19, g = r, b = r, a = r;

			for (uint32_t k = 0; k < ax.taps; k++) {
				r += wx[k] * p[4 * k];
				g += wx[k] * p[4 * k + 1];
				b += wx[k] * p[4 * k + 2];
				a += wx[k] * p[4 * k + 3];
			}
			const int v[4] = { r, g, b, a };

			for (int c = 0; c < 4; c++)
				d.row(y)[4 * x + c] = std::min(255, std::max(0, v[c] >> 20));
		}
	}
}

/* largest difference to the exact weights in double precision */
static int double_error(const Image &s, const Image &d, const Axis &ax, const Axis &ay)
{
	std::vector<double> t((size_t)s.bytes() + 4 * ax.taps);
	int worst = 0;

	for (uint32_t y = 0; y < d.h; y++) {
		std::fill(t.begin(), t.end(), 0.);
		for (uint32_t k = 0; k < ay.taps; k++)
			for (uint32_t x = 0; x < s.bytes(); x++)
				t[x] += ay.w[(size_t)y * ay.taps + k] * s.row(ay.start[y] + k)[x];
		for (uint32_t x = 0; x < d.w; x++)
			for (int c = 0; c < 4; c++) {
				double v = 0;

				for (uint32_t k = 0; k < ax.taps; k++)
					v += ax.w[(size_t)x * ax.taps + k] * t[(ax.start[x] + k) * 4 + c];
				worst = std::max(worst, abs((int)lrint(std::min(255., std::max(0., v))) - d.row(y)[4 * x + c]));
			}
	}
	return worst;
}

static Image run_scale(Pool &p, const Image &src, uint32_t dw, uint32_t dh, const Axis &ax, const Axis &ay,
		       size_t limit, unsigned int repeat, Timing &t)
{
	Image dst(dw, dh, 4);
	const Table tx = ax.table(32), ty = ay.table(1);
	Buf bx(p.c, tx.d.size()), by(p.c, ty.d.size());
	img_job j = {};
	uint32_t band = dh, rows;

	/* source rows of any band, then the largest band whose buffers stay below the limit */
	const auto span = [&](uint32_t b) {
		uint32_t m = 0;

		for (uint32_t y = 0; y < dh; y += b)
			m = std::max(m, ay.start[std::min(dh, y + b) - 1] + ay.taps - ay.start[y]);
		return m;
	};
	while (band > 1 && (size_t)span(band) * src.stride + (size_t)band * dst.stride > limit)
		band = (band + 1) / 2;
	rows = span(band);
	Buf in(p.c, (size_t)rows * src.stride), out(p.c, (size_t)band * dst.stride);

	bx.write(tx.d.data(), tx.d.size());
	by.write(ty.d.data(), ty.d.size());
	j.op = IMG_SCALE;
	j.w = src.bytes();
	j.src_stride = src.stride;
	j.dst_stride = dst.stride;
	j.dst_w = dw;
	j.nh = ax.taps, j.nv = ay.taps;
	j.xrec = IMG_REC(ax.taps), j.yrec = IMG_REC(ay.taps);
	ea_put(j.src, in.ea);
	ea_put(j.xtab, bx.ea);
	for (uint32_t b0 = 0; b0 < dh; b0 += band) {
		const uint32_t b1 = std::min(dh, b0 + band), s0 = ay.start[b0], s1 = ay.start[b1 - 1] + ay.taps;
		double t0 = now_s();

		in.write(src.row(s0), (size_t)(s1 - s0) * src.stride);
		t.up += now_s() - t0;
		t.up_bytes += (size_t)(s1 - s0) * src.stride;
		j.h = s1 - s0;
		j.src_y0 = s0;
		p.run(j, b1 - b0, repeat, t, [&](img_job &k, uint32_t y0, uint32_t y1) {
			k.y0 = y0;
			k.y1 = y1;
			ea_put(k.ytab, by.ea + (uint64_t)(b0 + y0) * j.yrec);
			ea_put(k.dst, out.ea + (uint64_t)y0 * dst.stride);
		});
		t0 = now_s();
		out.read(dst.row(b0), (size_t)(b1 - b0) * dst.stride);
		t.down += now_s() - t0;
		t.down_bytes += (size_t)(b1 - b0) * dst.stride;
	}
	return dst;
}

int main(int argc, char **argv)
{
	const char *const usage = "img-scale [options] WxH\n"
		" -k lanczos3 (default), lanczos2, bicubic or bilinear\n" COMMON_HELP;
	const Kernel *k = kernels;
	Options o;
	uint32_t dw, dh;
	int c, bad = 0;

	while ((c = getopt(argc, argv, COMMON_OPTS "k:")) != -1)
		if (c == 'k') {
			k = std::find_if(std::begin(kernels), std::end(kernels),
					 [](const Kernel &q) { return !strcmp(q.name, optarg); });
			if (k == std::end(kernels))
				return fputs(usage, stderr), 2;
		} else if (!o.common(c, optarg)) {
			return fputs(usage, stderr), 2;
		}
	if (optind + 1 != argc || sscanf(argv[optind], "%ux%u", &dw, &dh) != 2 || !dw || !dh || o.ch != 4)
		return fputs(usage, stderr), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		const Image src = o.in.empty() ? test_image(o.w, o.h, 4) : read_pnm(o.in, 4);
		const Axis ax(*k, src.w, dw, true), ay(*k, src.h, dh, false);
		Image ref(dw, dh, 4), dst;
		const double cpu = time_best(3, [&] { ref_scale(src, ref, ax, ay); }), mpix = dw * 1e-6 * dh;
		/* weights, intermediate rounding, the two final roundings */
		const int limit = (int)ceil(255 * (ay.err * ax.gain + ax.err * ay.gain) + ax.gain / 128 + 1) - 1;
		const int worst = double_error(src, ref, ax, ay);

		bad |= worst > limit;
		printf("%s %ux%u to %ux%u, %u x %u taps: CPU %.2f ms (%.1f Mpixel/s), largest error against double "
		       "%d, limit %d%s\n", k->name, src.w, src.h, dw, dh, ax.taps, ay.taps, cpu * 1e3, mpix / cpu, worst,
		       limit, worst > limit ? ": EXCEEDED" : "");
		if (o.spes.empty() && !o.out.empty())
			write_pnm(o.out, ref);
		if (o.spes.empty())
			return bad;
		Card card;

		for (unsigned int n : o.spes) {
			Pool p(card, o.dir + "/spu_scale.elf", n);
			Timing t;

			dst = run_scale(p, src, dw, dh, ax, ay, o.limit, o.repeat, t);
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
