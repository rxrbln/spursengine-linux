// SPDX-License-Identifier: GPL-2.0
/*
 * Batched complex single precision FFT, power of two sizes from 16 to what
 * fits the local store (8192): Stockham radix-4, a radix-2 pass at the end
 * of odd powers. Interleaved complex in card memory; between the passes
 * 4 real parts and 4 imaginary parts alternate.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define MATH_JOB fft_job
#include "math_spu.h"

typedef vector float vf;

#define PAT(a, b, c, d) { a, a + 1, a + 2, a + 3, b, b + 1, b + 2, b + 3, c, c + 1, c + 2, c + 3, d, d + 1, d + 2, d + 3 }
static const vector unsigned char even = PAT(0, 8, 16, 24), odd = PAT(4, 12, 20, 28);
static const vector unsigned char high = PAT(0, 16, 4, 20), low = PAT(8, 24, 12, 28);

/* twiddled radix-4 butterfly (forward) of a, b, c, d into r0..r3 */
#define BUTTERFLY(ar, ai, br, bi, cr, ci, dr, di) \
	const vf pr = spu_add(ar, cr), pi = spu_add(ai, ci), mr = spu_sub(ar, cr), mi = spu_sub(ai, ci); \
	const vf qr = spu_add(br, dr), qi = spu_add(bi, di), nr = spu_sub(br, dr), ni = spu_sub(bi, di); \
	const vf r0r = spu_add(pr, qr), r0i = spu_add(pi, qi); \
	const vf t2r = spu_sub(pr, qr), t2i = spu_sub(pi, qi); \
	const vf t1r = spu_add(mr, ni), t1i = spu_sub(mi, nr); \
	const vf t3r = spu_sub(mr, ni), t3i = spu_add(mi, nr);
#define TWIDDLE(k, wr, wi) \
	const vf r##k##r = spu_nmsub(t##k##i, wi, spu_mul(t##k##r, wr)), \
		 r##k##i = spu_madd(t##k##i, wr, spu_mul(t##k##r, wi));

static inline void transpose(vf *d, vf a, vf b, vf c, vf e)
{
	const vf ac = spu_shuffle(a, c, high), be = spu_shuffle(b, e, high);
	const vf ac2 = spu_shuffle(a, c, low), be2 = spu_shuffle(b, e, low);

	d[0] = spu_shuffle(ac, be, high);
	d[2] = spu_shuffle(ac, be, low);
	d[4] = spu_shuffle(ac2, be2, high);
	d[6] = spu_shuffle(ac2, be2, low);
}

/* stride 1: interleaved input, 4 butterflies side by side; tw: 6 vectors each */
static const vf *pass_first(vf *restrict y, const vf *restrict x, const vf *restrict tw, unsigned int n)
{
	const unsigned int q = n / 8;		/* vectors per quarter */

#pragma GCC unroll 2
	for (unsigned int p = 0; p < q; p += 2, y += 8, tw += 6) {
		const vf *xa = x + p, *xb = xa + q, *xc = xb + q, *xd = xc + q;
		const vf ar = spu_shuffle(xa[0], xa[1], even), ai = spu_shuffle(xa[0], xa[1], odd);
		const vf br = spu_shuffle(xb[0], xb[1], even), bi = spu_shuffle(xb[0], xb[1], odd);
		const vf cr = spu_shuffle(xc[0], xc[1], even), ci = spu_shuffle(xc[0], xc[1], odd);
		const vf dr = spu_shuffle(xd[0], xd[1], even), di = spu_shuffle(xd[0], xd[1], odd);
		BUTTERFLY(ar, ai, br, bi, cr, ci, dr, di)
		TWIDDLE(1, tw[0], tw[1])
		TWIDDLE(2, tw[2], tw[3])
		TWIDDLE(3, tw[4], tw[5])

		transpose(y, r0r, r1r, r2r, r3r);
		transpose(y + 1, r0i, r1i, r2i, r3i);
	}
	return tw;
}

/* one twiddled butterfly of 4 columns at x + q: quarters xs vectors apart, results ys apart */
#define COLUMN(x, y, xs, ys) { \
	BUTTERFLY((x)[0], (x)[1], (x)[xs], (x)[xs + 1], (x)[2 * (xs)], (x)[2 * (xs) + 1], (x)[3 * (xs)], (x)[3 * (xs) + 1]) \
	TWIDDLE(1, w1r, w1i) \
	TWIDDLE(2, w2r, w2i) \
	TWIDDLE(3, w3r, w3i) \
	(y)[0] = r0r; (y)[1] = r0i; \
	(y)[ys] = r1r; (y)[ys + 1] = r1i; \
	(y)[2 * (ys)] = r2r; (y)[2 * (ys) + 1] = r2i; \
	(y)[3 * (ys)] = r3r; (y)[3 * (ys) + 1] = r3i; }
#define SPLAT(v, i) spu_shuffle(v, v, (vector unsigned char)spu_splats((unsigned int)((i) * 0x04040404 + 0x00010203)))
#define WEIGHTS(tw) \
	const vf w1r = SPLAT((tw)[0], 0), w1i = SPLAT((tw)[0], 1), w2r = SPLAT((tw)[0], 2), w2i = SPLAT((tw)[0], 3), \
		 w3r = SPLAT((tw)[1], 0), w3i = SPLAT((tw)[1], 1);

/* n points left, stride s >= 4; tw: 2 vectors per butterfly */
static const vf *pass(vf *restrict y, const vf *restrict x, const vf *restrict tw, unsigned int n, unsigned int s)
{
	const unsigned int c = s / 2, xs = n / 4 * c;

	if (s == 4) {
#pragma GCC unroll 4
		for (unsigned int p = 0; p < n / 4; p++, x += 2, y += 8, tw += 2) {
			WEIGHTS(tw)
			COLUMN(x, y, xs, 2)
		}
		return tw;
	}
	for (unsigned int p = 0; p < n / 4; p++, x += c, y += 4 * c, tw += 2) {
		WEIGHTS(tw)

#pragma GCC unroll 4
		for (unsigned int q = 0; q < c; q += 2)
			COLUMN(x + q, y + q, xs, c)
	}
	return tw;
}

#define MERGE(y, r, i) (y)[0] = spu_shuffle(r, i, high); (y)[1] = spu_shuffle(r, i, low);

/* the last pass has no twiddles and interleaves */
static void pass_last4(vf *restrict y, const vf *restrict x, unsigned int s)
{
	const unsigned int c = s / 2;

#pragma GCC unroll 4
	for (unsigned int q = 0; q < c; q += 2, x += 2, y += 2) {
		BUTTERFLY(x[0], x[1], x[c], x[c + 1], x[2 * c], x[2 * c + 1], x[3 * c], x[3 * c + 1])
		MERGE(y, r0r, r0i)
		MERGE(y + c, t1r, t1i)
		MERGE(y + 2 * c, t2r, t2i)
		MERGE(y + 3 * c, t3r, t3i)
	}
}

static void pass_last2(vf *restrict y, const vf *restrict x, unsigned int s)
{
	const unsigned int c = s / 2;

#pragma GCC unroll 8
	for (unsigned int q = 0; q < c; q += 2, x += 2, y += 2) {
		const vf pr = spu_add(x[0], x[c]), pi = spu_add(x[1], x[c + 1]);
		const vf mr = spu_sub(x[0], x[c]), mi = spu_sub(x[1], x[c + 1]);

		MERGE(y, pr, pi)
		MERGE(y + c, mr, mi)
	}
}

/* destroys in; out NULL: the result stays in work or in. Returns where it is */
static vf *transform(vf *in, vf *work, vf *out, const vf *tw, unsigned int n)
{
	vf *x = work, *y = in, *t;
	unsigned int s = 4, m = n / 4;

	tw = pass_first(work, in, tw, n);
	for (; m > 4; m /= 4, s *= 4) {
		tw = pass(y, x, tw, m, s);
		t = x, x = y, y = t;
	}
	if (out)
		y = out;
	if (m == 4)
		pass_last4(y, x, s);
	else
		pass_last2(y, x, s);
	return y;
}

static void run(struct fft_job *j)
{
	const unsigned int n = j->n, bytes = n * 8, unit = fft_unit(n), ub = unit * bytes;
	const unsigned int units = (j->batch + unit - 1) / unit;
	char *heap = ls_heap();
	vf *const tw = (vf *)heap, *const work = (vf *)(heap += (j->tw_bytes + 127) & ~127);
	unsigned int u, v, b, i;

	heap += bytes;
	j->unit = unit;
	j->pipelined = heap + 4 * ub <= ls_heap() + ls_free();
	if (heap + (j->pipelined ? 4 : 1) * ub > ls_heap() + ls_free())
		return (void)(j->unit = 0);
	dma_get(tw, j->tw, j->tw_bytes, 0);
	dma_wait(1);

#define UNIT_BYTES(u) (((u) + 1) * unit <= j->batch ? ub : (j->batch - (u) * unit) * bytes)
#define UNIT_EA(base, u) ((base) + (unsigned long long)(u) * ub)
	/* tags 0, 1 input, 2, 3 output buffers */
	for (unsigned int r = 0; r < j->reps; r++) {
		if (!j->pipelined) {
			vf *const in = (vf *)heap;

			for (u = j->first; u < units; u += j->step) {
				dma_get(in, UNIT_EA(j->in, u), ub, 0);
				dma_wait(1);
				dma_put(transform(in, work, 0, tw, n), UNIT_EA(j->out, u), ub, 0);
				dma_wait(1);
			}
			continue;
		}
		if (j->first < units)
			dma_get(heap, UNIT_EA(j->in, j->first), UNIT_BYTES(j->first), 0);
		for (u = j->first, b = 0; u < units; u = v, b ^= 1) {
			char *const in = heap + b * ub, *const out = heap + (2 + b) * ub;

			v = u + j->step;
			if (v < units)
				dma_get(heap + (b ^ 1) * ub, UNIT_EA(j->in, v), UNIT_BYTES(v), b ^ 1);
			dma_wait(5 << b);
			for (i = 0; i < UNIT_BYTES(u); i += bytes)
				transform((vf *)(in + i), work, (vf *)(out + i), tw, n);
			dma_put(out, UNIT_EA(j->out, u), UNIT_BYTES(u), 2 + b);
		}
		dma_wait(15);
	}
}
