/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 1024 point complex FFT on the SPU: 5 radix-4 Stockham passes on
 * separate real and imaginary parts, 4 butterflies at a time.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPU_FFT_H
#define SPU_FFT_H

#define FV	(SUR_FFT / 4)		/* vectors of a real array */

/* [0..1] exp(-2 pi i k / 1024), [2..3] its square, [4..5] its cube, k < 256 */
static vec_float4 twiddle[6][FV / 4] ALIGNED;
static vec_float4 fft_re[2][FV] ALIGNED, fft_im[2][FV] ALIGNED;

struct cv { vec_float4 r, i; };

static inline struct cv cmul(struct cv a, vec_float4 wr, vec_float4 wi)
{
	return (struct cv){ spu_nmsub(a.i, wi, spu_mul(a.r, wr)), spu_madd(a.i, wr, spu_mul(a.r, wi)) };
}

static inline void butterfly(const vec_float4 *xr, const vec_float4 *xi, struct cv *y)
{
	const struct cv a = { xr[0], xi[0] }, b = { xr[FV / 4], xi[FV / 4] };
	const struct cv c = { xr[FV / 2], xi[FV / 2] }, d = { xr[3 * FV / 4], xi[3 * FV / 4] };
	const struct cv ac = { spu_add(a.r, c.r), spu_add(a.i, c.i) }, am = { spu_sub(a.r, c.r), spu_sub(a.i, c.i) };
	const struct cv bd = { spu_add(b.r, d.r), spu_add(b.i, d.i) }, bm = { spu_sub(b.r, d.r), spu_sub(b.i, d.i) };

	y[0] = (struct cv){ spu_add(ac.r, bd.r), spu_add(ac.i, bd.i) };
	y[1] = (struct cv){ spu_add(am.r, bm.i), spu_sub(am.i, bm.r) };
	y[2] = (struct cv){ spu_sub(ac.r, bd.r), spu_sub(ac.i, bd.i) };
	y[3] = (struct cv){ spu_sub(am.r, bm.i), spu_add(am.i, bm.r) };
}

static inline void transpose(vec_float4 *a, vec_float4 *b, vec_float4 *c, vec_float4 *d)
{
	const vec_uchar16 hi = { 0, 1, 2, 3, 16, 17, 18, 19, 4, 5, 6, 7, 20, 21, 22, 23 };
	const vec_uchar16 lo = { 8, 9, 10, 11, 24, 25, 26, 27, 12, 13, 14, 15, 28, 29, 30, 31 };
	const vec_float4 p = spu_shuffle(*a, *c, hi), q = spu_shuffle(*b, *d, hi);
	const vec_float4 r = spu_shuffle(*a, *c, lo), s = spu_shuffle(*b, *d, lo);

	*a = spu_shuffle(p, q, hi);
	*b = spu_shuffle(p, q, lo);
	*c = spu_shuffle(r, s, hi);
	*d = spu_shuffle(r, s, lo);
}

/* the first pass: neighbouring butterflies have different twiddles */
static void fft_pass0(const vec_float4 *restrict xr, const vec_float4 *restrict xi,
		      vec_float4 *restrict yr, vec_float4 *restrict yi)
{
	unsigned int p, u, i;

	for (p = 0; p < FV / 4; p += 4) {
		struct cv y[4][4];

#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			butterfly(xr + p + u, xi + p + u, y[u]);
#pragma GCC unroll 3
			for (i = 1; i < 4; i++)
				y[u][i] = cmul(y[u][i], twiddle[2 * i - 2][p + u], twiddle[2 * i - 1][p + u]);
			transpose(&y[u][0].r, &y[u][1].r, &y[u][2].r, &y[u][3].r);
			transpose(&y[u][0].i, &y[u][1].i, &y[u][2].i, &y[u][3].i);
		}
#pragma GCC unroll 4
		for (u = 0; u < 4; u++)
#pragma GCC unroll 4
			for (i = 0; i < 4; i++)
				yr[4 * (p + u) + i] = y[u][i].r, yi[4 * (p + u) + i] = y[u][i].i;
	}
}

/* s: vectors with the same twiddle, 1, 4, 16 or 64 */
static inline __attribute__((always_inline)) void fft_pass(const vec_float4 *restrict xr, const vec_float4 *restrict xi,
			    vec_float4 *restrict yr, vec_float4 *restrict yi, unsigned int s)
{
	unsigned int p, q, i, u;

	for (p = 0; p < FV / 4; p += 4) {
		struct cv y[4][4];

		/* 4 vectors: 4 twiddles for s = 1, else one */
#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			const unsigned int k = (p + u) / s * s * 4;

			butterfly(xr + p + u, xi + p + u, y[u]);
#pragma GCC unroll 3
			for (i = 1; i < 4 && s < FV / 4; i++)
				y[u][i] = cmul(y[u][i], spu_splats(((const float *)twiddle[2 * i - 2])[k]),
					       spu_splats(((const float *)twiddle[2 * i - 1])[k]));
		}
#pragma GCC unroll 4
		for (u = 0; u < 4; u++) {
			q = (p + u) % s;
#pragma GCC unroll 4
			for (i = 0; i < 4; i++) {
				const unsigned int o = ((p + u) / s * 4 + i) * s + q;

				yr[o] = y[u][i].r, yi[o] = y[u][i].i;
			}
		}
	}
}

static void fft_pass1(const vec_float4 *xr, const vec_float4 *xi, vec_float4 *yr, vec_float4 *yi)
{
	fft_pass(xr, xi, yr, yi, 1);
}

static void fft_pass4(const vec_float4 *xr, const vec_float4 *xi, vec_float4 *yr, vec_float4 *yi)
{
	fft_pass(xr, xi, yr, yi, 4);
}

static void fft_pass16(const vec_float4 *xr, const vec_float4 *xi, vec_float4 *yr, vec_float4 *yi)
{
	fft_pass(xr, xi, yr, yi, 16);
}

static void fft_pass64(const vec_float4 *xr, const vec_float4 *xi, vec_float4 *yr, vec_float4 *yi)
{
	fft_pass(xr, xi, yr, yi, 64);
}

/* xr, xi: input; r, i: fft_re and fft_im, all swapped for the (unscaled) inverse; result in [1] */
static __attribute__((noinline))
void fft(const vec_float4 *xr, const vec_float4 *xi, vec_float4 (*r)[FV], vec_float4 (*i)[FV])
{
	fft_pass0(xr, xi, r[1], i[1]);
	fft_pass1(r[1], i[1], r[0], i[0]);
	fft_pass4(r[0], i[0], r[1], i[1]);
	fft_pass16(r[1], i[1], r[0], i[0]);
	fft_pass64(r[0], i[0], r[1], i[1]);
}

#endif
