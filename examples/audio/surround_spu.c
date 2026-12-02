// SPDX-License-Identifier: GPL-2.0
/*
 * SPE side of the surround renderer. Binaural: partitioned FFT
 * convolution (overlap-save, frequency domain delay lines in main memory)
 * of any number of voices with filters of any length. Panner: voices into
 * 5.1 channels. Each job renders up to SUR_TMAX blocks of one share of the
 * voices; the host adds the shares.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_job.h"
#include "surround.h"
#include "spu_fft.h"

#define NOINLINE __attribute__((noinline))	/* the local store is nearly full */
#define SV	(SUR_BLOCK / 4)
#define NV	8			/* voices per DMA */
#define NX	(SUR_TMAX + 3)		/* input spectra in the local store */
#define TAG_VOICE	0		/* and 1 */
#define TAG_SOUND	2		/* and 3 */
#define TAG_H		4		/* and 5 */
#define TAG_X		6		/* .. 6 + NX - 1 */
#define TAG_FDL		16
#define TAG_OUT		17
#define TAG_JOB		18

struct spectrum { vec_float4 r[SV], i[SV]; };

static struct sur_job job ALIGNED;
static vec_float4 sound[2][SUR_TMAX + 1][SV] ALIGNED;
static union {
	struct {
		/* sum[t][ear]: all voices with their new filters, diff: old minus new of the moving ones */
		struct spectrum sum[SUR_TMAX][2], diff[SUR_TMAX][2];
		struct spectrum x[NX];		/* cache of input spectra, block number modulo NX */
		struct spectrum h[2][2][2];	/* double buffer of 2 partitions, 2 ears */
	} b;
	vec_float4 mix[SUR_TMAX][SUR_PAN][SV];
} ls ALIGNED;
static union {
	struct sur_voice v[2][NV];
	struct sur_pan_voice p[2][NV / 2];
} vb ALIGNED;
static vec_float4 outbuf[2][SV] ALIGNED;
static int xblock[NX];			/* the block in ls.b.x[] */
static u32 moved;			/* blocks with a difference */

static inline void zero(vec_float4 *p, u32 n)
{
	while (n--)
		*p++ = S(0);
}

/* blocks start .. start + n of a sound loop */
static NOINLINE void get_sound(u32 b, u64 ea, u32 blocks, u32 start, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		mfc_get(sound[b][i], ea + start * (u64)sizeof(sound[0][0]), sizeof(sound[0][0]), TAG_SOUND + b, 0, 0);
		if (++start == blocks)
			start = 0;
	}
}

static void fade(vec_float4 *s, float g0, float g1)
{
	const float d = (g1 - g0) / SUR_BLOCK;
	const vec_float4 lane = { 0, 1, 2, 3 }, four = S(4);
	vec_float4 n[4] = { lane, spu_add(lane, four), spu_add(lane, S(8)), spu_add(lane, S(12)) };
	u32 i, u;

	for (i = 0; i < SV; i += 4) {
		vec_float4 o[4];

#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			o[u] = spu_mul(s[i + u], spu_madd(n[u], S(d), S(g0)));
			n[u] = spu_add(n[u], S(16));
		}
#pragma GCC unroll 4
		for (u = 0; u < 4; u++)
			s[i + u] = o[u];
	}
}

/* x[n - k] for the vector of k = 4 m: element 0 of vector n / 4 - m, then 3, 2, 1 of the one below */
static const vec_uchar16 mirror = { 0, 1, 2, 3, 28, 29, 30, 31, 24, 25, 26, 27, 20, 21, 22, 23 };

/* spectra of blocks t and t + 1 from blocks t - 1 .. t + 1 of real input by one complex FFT; b may be NULL */
static NOINLINE void forward(const vec_float4 *in, struct spectrum *a, struct spectrum *b)
{
	const vec_float4 half = S(0.5f);
	const vec_float4 *zr = fft_re[1], *zi = fft_im[1];
	u32 k, u;

	fft(in, in + SV, fft_re, fft_im);

	const float dc[2] = { spu_extract(zr[0], 0), spu_extract(zi[0], 0) };
	const float ny[2] = { spu_extract(zr[FV / 2], 0), spu_extract(zi[FV / 2], 0) };

	for (k = 0; k < SV; k += 4) {
		vec_float4 o[4][4];

#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			const u32 m = (FV - k - u) & (FV - 1), l = FV - 1 - k - u;
			const vec_float4 cr = spu_shuffle(zr[m], zr[l], mirror), ci = spu_shuffle(zi[m], zi[l], mirror);
			const vec_float4 r = zr[k + u], i = zi[k + u];

			o[u][0] = spu_mul(spu_add(r, cr), half);
			o[u][1] = spu_mul(spu_sub(i, ci), half);
			o[u][2] = spu_mul(spu_add(i, ci), half);
			o[u][3] = spu_mul(spu_sub(cr, r), half);
		}
#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			a->r[k + u] = o[u][0], a->i[k + u] = o[u][1];
			if (b)
				b->r[k + u] = o[u][2], b->i[k + u] = o[u][3];
		}
	}
	a->r[0] = spu_insert(dc[0], a->r[0], 0);
	a->i[0] = spu_insert(ny[0], a->i[0], 0);
	if (b) {
		b->r[0] = spu_insert(dc[1], b->r[0], 0);
		b->i[0] = spu_insert(ny[1], b->i[0], 0);
	}
}

/* both ears by one complex FFT: left in the real, right in the imaginary part; result in fft_*[1] */
static NOINLINE void inverse(const struct spectrum *s)
{
	const struct spectrum *l = s, *r = s + 1;
	u32 k;

	for (k = 0; k < SV; k++) {
		fft_re[0][k] = spu_sub(l->r[k], r->i[k]);
		fft_im[0][k] = spu_add(l->i[k], r->r[k]);
	}
	for (k = SV; k < FV; k++) {
		const u32 m = k == SV ? SV - 1 : FV - k, b = FV - 1 - k;	/* m: lane 0 of k == SV is set below */
		const vec_float4 lr = spu_shuffle(l->r[m], l->r[b], mirror), li = spu_shuffle(l->i[m], l->i[b], mirror);
		const vec_float4 rr = spu_shuffle(r->r[m], r->r[b], mirror), ri = spu_shuffle(r->i[m], r->i[b], mirror);

		fft_re[0][k] = spu_add(lr, ri);
		fft_im[0][k] = spu_sub(rr, li);
	}
	fft_re[0][0] = spu_insert(spu_extract(l->r[0], 0), fft_re[0][0], 0);
	fft_im[0][0] = spu_insert(spu_extract(r->r[0], 0), fft_im[0][0], 0);
	fft_re[0][SV] = spu_insert(spu_extract(l->i[0], 0), fft_re[0][SV], 0);
	fft_im[0][SV] = spu_insert(spu_extract(r->i[0], 0), fft_im[0][SV], 0);
	fft(fft_im[0], fft_re[0], fft_im, fft_re);
}

/* a + b and a - b rounded to nearest: truncation makes sums of many voices and partitions too small */
static inline vec_float4 add_nearest(vec_float4 a, vec_float4 b)
{
	const vec_float4 t = spu_add(a, b), e = spu_add(spu_sub(a, t), b);

	return spu_add(t, spu_add(e, e));
}

static inline vec_float4 sub_nearest(vec_float4 a, vec_float4 b)
{
	const vec_float4 t = spu_sub(a, b), e = spu_sub(spu_sub(a, t), b);

	return spu_add(t, spu_add(e, e));
}

/*
 * y[ear] += x0 h0[ear] + x1 h1[ear], d[ear] -= the same; x1 NULL: one
 * partition, d NULL: no difference. Wrong for bin 0.
 */
static inline __attribute__((always_inline))
void mac(struct spectrum *restrict y, struct spectrum *restrict d, const struct spectrum *restrict x0,
	 const struct spectrum *restrict x1, const struct spectrum *restrict h0,
	 const struct spectrum *restrict h1)
{
	u32 k, u, e;

	for (k = 0; k < SV; k += 4) {
		vec_float4 yr[4][2], yi[4][2], dr[4][2], di[4][2];

#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			const vec_float4 ar = x0->r[k + u], ai = x0->i[k + u];
			const vec_float4 br = x1 ? x1->r[k + u] : S(0), bi = x1 ? x1->i[k + u] : S(0);

#pragma GCC unroll 2
			for (e = 0; e < 2; e++) {
				const vec_float4 hr = h0[e].r[k + u], hi = h0[e].i[k + u];
				const vec_float4 gr = x1 ? h1[e].r[k + u] : S(0), gi = x1 ? h1[e].i[k + u] : S(0);
				vec_float4 pr = spu_nmsub(ai, hi, spu_mul(ar, hr)), pi = spu_madd(ai, hr, spu_mul(ar, hi));

				if (x1) {
					pr = spu_nmsub(bi, gi, spu_madd(br, gr, pr));
					pi = spu_madd(bi, gr, spu_madd(br, gi, pi));
				}
				yr[u][e] = add_nearest(y[e].r[k + u], pr);
				yi[u][e] = add_nearest(y[e].i[k + u], pi);
				if (d) {
					dr[u][e] = sub_nearest(d[e].r[k + u], pr);
					di[u][e] = sub_nearest(d[e].i[k + u], pi);
				}
			}
		}
#pragma GCC unroll 4
		for (u = 0; u < 4; u++)
#pragma GCC unroll 2
			for (e = 0; e < 2; e++) {
				y[e].r[k + u] = yr[u][e];
				y[e].i[k + u] = yi[u][e];
				if (d) {
					d[e].r[k + u] = dr[u][e];
					d[e].i[k + u] = di[u][e];
				}
			}
	}
}

/* bin 0 is not a complex number: its new value for y[ear], subtract as for d */
static NOINLINE vec_float4 bin0(const struct spectrum *y, const struct spectrum *x0, const struct spectrum *x1,
				const struct spectrum *h0, const struct spectrum *h1, u32 subtract)
{
	const vec_uchar16 join = { 0, 1, 2, 3, 16, 17, 18, 19, 0, 1, 2, 3, 16, 17, 18, 19 };
	const vec_float4 x = spu_shuffle(x0->r[0], x0->i[0], join), z = spu_shuffle(x1->r[0], x1->i[0], join);
	const vec_uchar16 ears = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
#define BIN0(s)	spu_shuffle(spu_shuffle((s)[0].r[0], (s)[0].i[0], join), spu_shuffle((s)[1].r[0], (s)[1].i[0], join), ears)
	const vec_float4 p = spu_madd(x, BIN0(h0), spu_mul(z, BIN0(h1))), o = BIN0(y);

	return subtract ? sub_nearest(o, p) : add_nearest(o, p);
}

static NOINLINE void set_bin0(struct spectrum *y, vec_float4 v)
{
	y[0].r[0] = spu_insert(spu_extract(v, 0), y[0].r[0], 0);
	y[0].i[0] = spu_insert(spu_extract(v, 1), y[0].i[0], 0);
	y[1].r[0] = spu_insert(spu_extract(v, 2), y[1].r[0], 0);
	y[1].i[0] = spu_insert(spu_extract(v, 3), y[1].i[0], 0);
}

static NOINLINE void mac1(struct spectrum *restrict y, const struct spectrum *restrict x0,
			  const struct spectrum *restrict h0)
{
	mac(y, 0, x0, 0, h0, 0);
}

static NOINLINE void mac2(struct spectrum *restrict y, const struct spectrum *restrict x0,
			  const struct spectrum *restrict x1, const struct spectrum *restrict h0,
			  const struct spectrum *restrict h1)
{
	mac(y, 0, x0, x1, h0, h1);
}

static NOINLINE void mac1d(struct spectrum *restrict y, struct spectrum *restrict d,
			  const struct spectrum *restrict x0, const struct spectrum *restrict h0)
{
	mac(y, d, x0, 0, h0, 0);
}

static NOINLINE void mac2d(struct spectrum *restrict y, struct spectrum *restrict d,
			  const struct spectrum *restrict x0, const struct spectrum *restrict x1,
			  const struct spectrum *restrict h0, const struct spectrum *restrict h1)
{
	mac(y, d, x0, x1, h0, h1);
}

/* input spectrum of block t (< 0: earlier jobs) into its cache slot */
static inline u32 xslot(int t)
{
	return (u32)(t + (int)(job.ring + NX) * NX) % NX;
}

static NOINLINE void get_x(const struct sur_voice *v, int t)
{
	const u32 s = xslot(t);

	if (xblock[s] == t)
		return;
	xblock[s] = t;
	dma_wait(1 << TAG_FDL | 1 << (TAG_X + s));
	mfc_get(&ls.b.x[s], v->fdl + ((job.slot + job.ring + t) % job.ring) * (u64)sizeof(struct spectrum),
		sizeof(struct spectrum), TAG_X + s, 0, 0);
}

static void get_h(u32 b, u32 dir, u32 p)
{
	const u32 n = job.parts - p < 2 ? job.parts - p : 2;

	mfc_get(ls.b.h[b], job.filters + ((u64)dir * job.parts + p) * 2 * sizeof(struct spectrum),
		n * 2 * sizeof(struct spectrum), TAG_H + b, 0, 0);
}

/* everything filter dir does for blocks t0 .. t1 */
static void convolve(const struct sur_voice *v, u32 dir, int t0, int t1)
{
	u32 p, b = 0;
	int t;

	get_h(0, dir, 0);
	for (p = 0; p < job.parts; p += 2, b ^= 1) {
		const u32 two = p + 1 < job.parts;

		for (t = t0 - (int)p - (int)two; t <= t1 - (int)p; t++)
			get_x(v, t);
		if (p + 2 < job.parts)
			get_h(b ^ 1, dir, p + 2);
		dma_wait(1 << (TAG_H + b) | ((1 << NX) - 1) << TAG_X);
		if (!two)	/* bin0 always takes two partitions */
			for (t = 0; t < 2; t++)
				ls.b.h[b][1][t].r[0] = ls.b.h[b][1][t].i[0] = S(0);
		/* the input of the next round: not in use now */
		for (t = (int)p + 2; t < (int)p + 4 && t < (int)job.parts; t++)
			get_x(v, t0 - t);
		for (t = t0; t <= t1; t++) {
			const struct spectrum *x0 = &ls.b.x[xslot(t - p)], *x1 = &ls.b.x[xslot(t - p - 1)];
			const struct spectrum *h0 = ls.b.h[b][0], *h1 = ls.b.h[b][1];
			const int is_new = v->dir[t + 1] == dir, is_old = v->dir[t] == dir;
			struct spectrum *y = is_new ? ls.b.sum[t] : ls.b.diff[t], *d = ls.b.diff[t];
			vec_float4 by, bd;

			if (!is_new && !is_old)
				continue;
			by = bin0(y, x0, x1, h0, h1, 0);
			bd = bin0(d, x0, x1, h0, h1, 1);
			if (is_new && !is_old) {
				if (two)
					mac2d(y, d, x0, x1, h0, h1);
				else
					mac1d(y, d, x0, h0);
				set_bin0(d, bd);
			} else if (two)
				mac2(y, x0, x1, h0, h1);
			else
				mac1(y, x0, h0);
			set_bin0(y, by);
		}
	}
}

static void voice(struct sur_voice *v, u32 b)
{
	const int n = job.blocks;
	int t, u;

	dma_wait(1 << (TAG_SOUND + b));
	if (job.first)
		zero(sound[b][0], SV);
	for (t = 0; t <= n; t++)
		fade(sound[b][t], v->gain[t], v->gain[t + 1]);

	dma_wait(((1 << NX) - 1) << TAG_X);
	for (t = 0; t < NX; t++)
		xblock[t] = 1 << 30;
	for (t = 0; t < n; t += 2) {
		struct spectrum *x0 = &ls.b.x[xslot(t)], *x1 = t + 1 < n ? &ls.b.x[xslot(t + 1)] : 0;

		forward(sound[b][t], x0, x1);
		xblock[xslot(t)] = t;
		if (x1)
			xblock[xslot(t + 1)] = t + 1;
	}
	if (job.parts > 1)
		for (t = 0; t < n; t++)
			mfc_put(&ls.b.x[xslot(t)], v->fdl + ((job.slot + t) % job.ring) * (u64)sizeof(struct spectrum),
				sizeof(struct spectrum), TAG_FDL, 0, 0);

	/* each distinct direction once, over the blocks from its first to its last use */
	for (t = 0; t <= n; t++) {
		int last = 0;

		for (u = 0; u < t && v->dir[u] != v->dir[t]; u++)
			;
		if (u < t)
			continue;
		for (u = t; u <= n; u++)
			if (v->dir[u] == v->dir[t])
				last = u;
		/* dir[u] is new in block u - 1 and old in block u */
		convolve(v, v->dir[t], t ? t - 1 : 0, last < n ? last : n - 1);
	}
	for (t = 0; t < n; t++)
		if (v->dir[t] != v->dir[t + 1])
			moved |= 1 << t;
	dma_wait(1 << TAG_FDL);
}

/* faded output block t */
static void finish(u32 t)
{
	vec_float4 w = { 1 - 0.5f / SUR_BLOCK, 1 - 1.5f / SUR_BLOCK, 1 - 2.5f / SUR_BLOCK, 1 - 3.5f / SUR_BLOCK };
	const vec_float4 step = S(-4.0f / SUR_BLOCK);
	u32 k;

	inverse(ls.b.sum[t]);
	dma_wait(1 << TAG_OUT);
	for (k = 0; k < SV; k++) {
		outbuf[0][k] = fft_re[1][SV + k];
		outbuf[1][k] = fft_im[1][SV + k];
	}
	if (moved >> t & 1) {
		inverse(ls.b.diff[t]);
		for (k = 0; k < SV; k++, w = spu_add(w, step)) {
			outbuf[0][k] = spu_madd(w, fft_re[1][SV + k], outbuf[0][k]);
			outbuf[1][k] = spu_madd(w, fft_im[1][SV + k], outbuf[1][k]);
		}
	}
	mfc_put(outbuf, job.out + t * (u64)sizeof(outbuf), sizeof(outbuf), TAG_OUT, 0, 0);
}

static void binaural(void)
{
	u32 i, t;

	zero(ls.b.sum[0][0].r, job.blocks * 4 * SV);
	zero(ls.b.diff[0][0].r, job.blocks * 4 * SV);
	moved = 0;
	for (i = 0; i < job.nvoices; i++) {
		const u32 c = i / NV & 1;
		struct sur_voice *v = &vb.v[c][i % NV];
		const struct sur_voice *next = i % NV == NV - 1 ? vb.v[c ^ 1] : v + 1;

		if (!i) {
			mfc_get(vb.v[0], job.voices, sizeof(vb.v[0]), TAG_VOICE, 0, 0);
			mfc_get(vb.v[1], job.voices + sizeof(vb.v[0]), sizeof(vb.v[0]), TAG_VOICE + 1, 0, 0);
			dma_wait(1 << TAG_VOICE);
			get_sound(0, v->sound, v->sound_blocks, v->start ? v->start - 1 : v->sound_blocks - 1,
				  job.blocks + 1);
		}
		if (i % NV == NV - 1)
			dma_wait(2 << TAG_VOICE | 1 << TAG_VOICE);
		if (i + 1 < job.nvoices)
			get_sound(~i & 1, next->sound, next->sound_blocks,
				  next->start ? next->start - 1 : next->sound_blocks - 1, job.blocks + 1);
		voice(v, i & 1);
		if (i % NV == NV - 1)
			mfc_get(vb.v[c], job.voices + (i / NV + 2) * (u64)sizeof(vb.v[0]), sizeof(vb.v[0]),
				TAG_VOICE + c, 0, 0);
	}
	for (t = 0; t < job.blocks; t++)
		finish(t);
	dma_wait(1 << TAG_OUT | 3 << TAG_VOICE);
}

/* one block of a voice into all channels */
static NOINLINE void pan(vec_float4 (*restrict m)[SV], const vec_float4 *restrict s, const float *g0, const float *g1)
{
	const vec_float4 lane = { 0, 1, 2, 3 };
	vec_float4 g[SUR_PAN], step[SUR_PAN], o[4][SUR_PAN];
	u32 c, i, u;

#pragma GCC unroll 6
	for (c = 0; c < SUR_PAN; c++) {
		const float d = (g1[c] - g0[c]) / SUR_BLOCK;

		g[c] = spu_madd(lane, S(d), S(g0[c]));
		step[c] = S(4 * d);
	}
	for (i = 0; i < SV; i += 4) {
#pragma GCC unroll 4
		for (u = 0; u < 4; u++)
#pragma GCC unroll 6
			for (c = 0; c < SUR_PAN; c++) {
				o[u][c] = spu_madd(s[i + u], g[c], m[c][i + u]);
				g[c] = spu_add(g[c], step[c]);
			}
#pragma GCC unroll 4
		for (u = 0; u < 4; u++)
#pragma GCC unroll 6
			for (c = 0; c < SUR_PAN; c++)
				m[c][i + u] = o[u][c];
	}
}

static void panner(void)
{
	u32 i, t;

	zero(ls.mix[0][0], job.blocks * SUR_PAN * SV);
	for (i = 0; i < job.nvoices; i++) {
		const u32 n = NV / 2, c = i / n & 1;
		struct sur_pan_voice *v = &vb.p[c][i % n];
		const struct sur_pan_voice *next = i % n == n - 1 ? vb.p[c ^ 1] : v + 1;

		if (!i) {
			mfc_get(vb.p[0], job.voices, sizeof(vb.p[0]), TAG_VOICE, 0, 0);
			mfc_get(vb.p[1], job.voices + sizeof(vb.p[0]), sizeof(vb.p[0]), TAG_VOICE + 1, 0, 0);
			dma_wait(1 << TAG_VOICE);
			get_sound(0, v->sound, v->sound_blocks, v->start, job.blocks);
		}
		if (i % n == n - 1)
			dma_wait(3 << TAG_VOICE);
		if (i + 1 < job.nvoices)
			get_sound(~i & 1, next->sound, next->sound_blocks, next->start, job.blocks);
		dma_wait(1 << (TAG_SOUND + (i & 1)));
		for (t = 0; t < job.blocks; t++)
			pan(ls.mix[t], sound[i & 1][t], v->gain[t], v->gain[t + 1]);
		if (i % n == n - 1)
			mfc_get(vb.p[c], job.voices + (i / n + 2) * (u64)sizeof(vb.p[0]), sizeof(vb.p[0]),
				TAG_VOICE + c, 0, 0);
	}
	for (t = 0; t < job.blocks; t++)
		mfc_put(ls.mix[t], job.out + t * (u64)sizeof(ls.mix[0]), sizeof(ls.mix[0]), TAG_OUT, 0, 0);
	dma_wait(1 << TAG_OUT | 3 << TAG_VOICE);
}

int main(void)
{
	u64 ea;

	while ((ea = job_wait())) {
		mfc_get(&job, ea, sizeof(job), TAG_JOB, 0, 0);
		dma_wait(1 << TAG_JOB);
		spu_write_decrementer(~0u);
		if (job.first && job.mode == SUR_BINAURAL) {
			mfc_get(twiddle, job.twiddles, sizeof(twiddle), TAG_JOB, 0, 0);
			dma_wait(1 << TAG_JOB);
		}
		if (job.mode == SUR_BINAURAL)
			binaural();
		else
			panner();
		job.ticks = ~spu_read_decrementer();
		mfc_put(&job, ea, sizeof(job), TAG_JOB, 0, 0);
		dma_wait(1 << TAG_JOB);
		spu_write_out_intr_mbox(1);
	}
	return 0;
}
