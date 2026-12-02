/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Host side common to the image examples: 8-bit images with 128-byte row
 * stride, PNM files, a test picture, the SPE pool and the job runner.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef IMAGE_HPP
#define IMAGE_HPP

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <unistd.h>
#include "ps3spe.hpp"
#include "img_job.h"

struct Image {
	uint32_t w = 0, h = 0, ch = 1, stride = 0;
	std::vector<uint8_t> d;

	Image() {}
	Image(uint32_t w_, uint32_t h_, uint32_t c) : w(w_), h(h_), ch(c), stride((w_ * c + 127) & ~127u),
		d((size_t)stride * h_) {}
	uint32_t bytes() const { return w * ch; }
	uint8_t *row(uint32_t y) { return d.data() + (size_t)y * stride; }
	const uint8_t *row(uint32_t y) const { return d.data() + (size_t)y * stride; }
	/* rows equal apart from the stride padding */
	size_t differing(const Image &o) const
	{
		size_t n = 0;

		for (uint32_t y = 0; y < h; y++)
			for (uint32_t x = 0; x < bytes(); x++)
				n += row(y)[x] != o.row(y)[x];
		return n;
	}
};

/* zone plate, gradients, hard edges and impulse noise */
static inline Image test_image(uint32_t w, uint32_t h, uint32_t ch, uint32_t seed = 1)
{
	Image m(w, h, ch);
	uint32_t r = seed * 2654435761u | 1;

	for (uint32_t y = 0; y < h; y++)
		for (uint32_t x = 0; x < w; x++) {
			const double dx = x - w * .5, dy = y - h * .5;
			const int zone = (int)(127.5 + 127.5 * cos((dx * dx + dy * dy) * 1.5 / (w + h)));

			for (uint32_t c = 0; c < ch; c++) {
				int v = c == 0 ? zone : c == 1 ? (int)(255ull * x / w) : c == 2 ?
					((x / 40 + y / 24) & 1 ? 230 : 20) : 255 - (int)(255ull * y / h);

				if (y * 3ull > h * 2ull)
					v = ((x * 5 / w + c) & 1) * 160 + 40;
				r ^= r << 13, r ^= r >> 17, r ^= r << 5;
				v += (int)(r >> 8 & 31) - 16;
				if (!(r >> 13 & 63))
					v = r & 1 ? 255 : 0;
				m.row(y)[x * ch + c] = std::min(255, std::max(0, v));
			}
		}
	return m;
}

static inline unsigned int pnm_number(FILE *f)
{
	int c = fgetc(f);
	unsigned long v = 0;

	while (c == '#' || isspace(c)) {
		if (c == '#')
			while (c != '\n' && c != EOF)
				c = fgetc(f);
		c = fgetc(f);
	}
	if (!isdigit(c))
		throw std::runtime_error("bad PNM header");
	for (; isdigit(c); c = fgetc(f))
		if ((v = v * 10 + c - '0') > 1 << 24)
			throw std::runtime_error("PNM size out of range");
	return v;
}

/* P5 gives ch 1; P6 ch 4 with alpha 255; want 4: grey is spread */
static inline Image read_pnm(const std::string &name, uint32_t want = 0)
{
	std::unique_ptr<FILE, int (*)(FILE *)> f(fopen(name.c_str(), "rb"), fclose);

	if (!f)
		throw std::runtime_error(name + ": " + strerror(errno));
	const int p = fgetc(f.get()), k = fgetc(f.get());

	if (p != 'P' || (k != '5' && k != '6'))
		throw std::runtime_error(name + ": no binary PGM or PPM");
	const uint32_t w = pnm_number(f.get()), h = pnm_number(f.get()), max = pnm_number(f.get());
	const uint32_t in = k == '6' ? 3 : 1;

	if (!w || !h || max != 255)
		throw std::runtime_error(name + ": only 8-bit images with maximum 255");
	Image m(w, h, in == 3 || want == 4 ? 4 : 1);
	std::vector<uint8_t> b((size_t)w * in);

	for (uint32_t y = 0; y < h; y++) {
		if (fread(b.data(), in, w, f.get()) != w)
			throw std::runtime_error(name + ": short file");
		for (uint32_t x = 0; x < w; x++)
			for (uint32_t c = 0; c < m.ch; c++)
				m.row(y)[x * m.ch + c] = c == 3 ? 255 : b[x * in + (in == 3 ? c : 0)];
	}
	return m;
}

static inline void write_pnm(const std::string &name, const Image &m)
{
	FILE *const f = fopen(name.c_str(), "wb");
	const uint32_t n = m.ch == 4 ? 3 : 1;

	if (!f)
		throw std::runtime_error(name + ": " + strerror(errno));
	fprintf(f, "P%c\n%u %u\n255\n", n == 3 ? '6' : '5', m.w, m.h);
	for (uint32_t y = 0; y < m.h; y++)
		for (uint32_t x = 0; x < m.w; x++)
			fwrite(m.row(y) + x * m.ch, 1, n, f);
	if (fclose(f))
		throw std::runtime_error(name + ": " + strerror(errno));
}

/* big-endian tables for the card */
struct Table {
	std::vector<uint8_t> d;

	void u8(uint8_t v) { d.push_back(v); }
	void s16(int v) { u8(v >> 8), u8(v); }
	void u32(uint32_t v) { s16(v >> 16), s16(v); }
	void align(size_t a) { d.resize((d.size() + a - 1) / a * a); }
};

static inline void ea_put(uint32_t *w, uint64_t ea) { w[0] = ea >> 32, w[1] = (uint32_t)ea; }

struct Timing {
	double up = 0, comp = 0, down = 0;	/* seconds */
	uint64_t ticks = 0, wait = 0;		/* decrementer, all SPEs */
	size_t up_bytes = 0, down_bytes = 0;
	unsigned int bands = 0;
};

struct Pool {
	Card &c;
	Program p;
	Buf jobs, stats;
	std::vector<std::unique_ptr<Spe>> spe;
	uint32_t seq = 0;
	enum { JOB = (sizeof(img_job) + 127) & ~127u };

	Pool(Card &card, const std::string &elf, unsigned int n)
		: c(card), p(card, elf.c_str()), jobs(card, n * JOB), stats(card, n * sizeof(img_stat))
	{
		for (unsigned int i = 0; i < n; i++)
			spe.emplace_back(new Spe(p));
	}
	/* ends the SPU programs by their return from main */
	void finish()
	{
		for (auto &s : spe) {
			s->send_ea(0);
			const struct spurs_stop st = s->wait();

			if (st.reason != SP3_STOP_APP_EXIT)
				throw std::runtime_error("SPU program stopped, reason " + std::to_string(st.reason));
		}
		spe.clear();
	}
	/* one job per SPE (rows split evenly); returns the best time of repeat runs */
	void run(const img_job &base, uint32_t rows, unsigned int repeat, Timing &t,
		 const std::function<void(img_job &, uint32_t, uint32_t)> &part)
	{
		const unsigned int n = std::min<size_t>(spe.size(), rows);
		double best = 1e9;
		uint64_t ticks = 0, wait = 0;

		for (unsigned int k = 0; k < repeat; k++) {
			std::vector<uint8_t> b(n * JOB);

			seq++;
			for (unsigned int i = 0; i < n; i++) {
				img_job j = base;

				ea_put(j.stat, stats.ea + i * sizeof(img_stat));
				j.seq = seq;
				part(j, (uint64_t)rows * i / n, (uint64_t)rows * (i + 1) / n);
				for (size_t w = 0; w < sizeof(j) / 4; w++)
					spurs_put_be32(&b[i * JOB + 4 * w], ((uint32_t *)&j)[w]);
			}
			jobs.write(b.data(), b.size());
			const double t0 = now_s();

			for (unsigned int i = 0; i < n; i++)
				spe[i]->send_ea(jobs.ea + i * JOB);
			for (unsigned int i = 0; i < n; i++)
				if (spe[i]->recv(Spe::OUT_INTR, 60) != seq)
					throw std::runtime_error("wrong sequence number from an SPE");
			const double dt = now_s() - t0;
			std::vector<img_stat> st(n);
			uint64_t tk = 0, wt = 0;

			stats.read(st.data(), n * sizeof(img_stat));
			for (auto &s : st) {
				if (__builtin_bswap32(s.seq) != seq)
					throw std::runtime_error("stale SPE status");
				if (s.status)
					throw std::runtime_error(__builtin_bswap32(s.status) == IMG_ERR_LS ?
						"job does not fit the local store" : "SPE refused the job");
				tk += __builtin_bswap32(s.ticks);
				wt += __builtin_bswap32(s.dma_wait);
			}
			if (dt < best)
				best = dt, ticks = tk, wait = wt;
		}
		t.comp += best;
		t.ticks += ticks;
		t.wait += wait;
		t.bands++;
	}
};

/* Window filter over the whole image, in bands that keep the card memory below limit bytes. */
static inline Image run_stencil(Pool &p, const Image &src, img_job j, const Table *tab, size_t limit,
				unsigned int repeat, Timing &t)
{
	const uint32_t ry = j.radius;
	const uint32_t fit = std::max<size_t>(limit / (2 * (size_t)src.stride), 2 * ry + 2);
	const uint32_t band = std::min(src.h, fit - 2 * ry);
	Image dst(src.w, src.h, src.ch);
	Buf in(p.c, (size_t)std::min(src.h, band + 2 * ry) * src.stride), out(p.c, (size_t)band * src.stride);
	std::unique_ptr<Buf> tb;

	if (tab) {
		tb.reset(new Buf(p.c, tab->d.size()));
		tb->write(tab->d.data(), tab->d.size());
		ea_put(j.tab, tb->ea);
		j.tab_bytes = tab->d.size();
	}
	j.w = src.bytes();
	j.step = src.ch;
	j.src_stride = j.dst_stride = src.stride;
	ea_put(j.src, in.ea);
	for (uint32_t b0 = 0; b0 < src.h; b0 += band) {
		const uint32_t b1 = std::min(src.h, b0 + band), s0 = b0 > ry ? b0 - ry : 0, s1 = std::min(src.h, b1 + ry);
		double t0 = now_s();

		in.write(src.row(s0), (size_t)(s1 - s0) * src.stride);
		t.up += now_s() - t0;
		t.up_bytes += (size_t)(s1 - s0) * src.stride;
		j.h = s1 - s0;
		p.run(j, b1 - b0, repeat, t, [&](img_job &k, uint32_t y0, uint32_t y1) {
			k.y0 = b0 - s0 + y0;
			k.y1 = b0 - s0 + y1;
			ea_put(k.dst, out.ea + (uint64_t)y0 * src.stride);
		});
		t0 = now_s();
		out.read(dst.row(b0), (size_t)(b1 - b0) * src.stride);
		t.down += now_s() - t0;
		t.down_bytes += (size_t)(b1 - b0) * src.stride;
	}
	return dst;
}

/* best of n runs */
static inline double time_best(unsigned int n, const std::function<void()> &f)
{
	double best = 1e9;

	while (n--) {
		const double t0 = now_s();

		f();
		best = std::min(best, now_s() - t0);
	}
	return best;
}

static inline void report(unsigned int nspe, const Timing &t, double cpu, double mpix, const std::string &verdict)
{
	printf("  %u SPE: compute %7.2f ms (%6.1f Mpixel/s, %4.1fx CPU), DMA wait %4.1f %%, upload %.2f ms, "
	       "download %.2f ms, total %.2f ms, %u band%s: %s\n", nspe, t.comp * 1e3, mpix / t.comp, cpu / t.comp,
	       t.ticks ? 100. * t.wait / t.ticks : 0, t.up * 1e3, t.down * 1e3, (t.up + t.comp + t.down) * 1e3,
	       t.bands, t.bands == 1 ? "" : "s", verdict.c_str());
}

/* options shared by the three programs */
struct Options {
	uint32_t w = 1920, h = 1080, ch = 4;
	std::vector<unsigned int> spes = { 1, 2, 4 };
	unsigned int repeat = 5;
	size_t limit = 64 << 20;
	std::string in, out, dir = ".";

	bool common(int c, const char *a)
	{
		switch (c) {
		case 'g': return sscanf(a, "%ux%u", &w, &h) == 2 && w && h;
		case 'c': ch = atoi(a); return ch == 1 || ch == 4;
		case 'n':	/* 0: CPU only */
			spes.assign(atoi(a) != 0, atoi(a));
			return atoi(a) >= 0 && atoi(a) <= 4;
		case 't': repeat = atoi(a); return repeat >= 1;
		case 'm': limit = (size_t)(atof(a) * (1 << 20)); return limit > 0;
		case 'i': in = a; return true;
		case 'o': out = a; return true;
		case 'd': dir = a; return true;
		}
		return false;
	}
};
#define COMMON_OPTS	"g:c:n:t:m:i:o:d:"
#define COMMON_HELP	" -g WxH test picture  -i in.pgm|ppm  -o out.pgm|ppm  -c 1|4 channels\n" \
			" -n SPEs (default 1, 2 and 4; 0: CPU only)  -t timing runs  -m card memory in MiB  -d directory of the SPU programs\n"

#endif
