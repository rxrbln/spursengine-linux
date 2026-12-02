// SPDX-License-Identifier: GPL-2.0
/*
 * Double precision: DAXPY in local store and through card memory, DGEMM
 * of 32x32 blocks in local store.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define MATH_JOB dp_job
#include "math_spu.h"

typedef vector double vd;

#define CHUNK 2048	/* elements per 16 KB DMA */
#define M 32

static vd x[2][CHUNK / 2] ALIGNED, y[2][CHUNK / 2] ALIGNED;

/* whole groups of 8 vectors: the buffers have room. Loads, then arithmetic, then stores */
static void daxpy(vd *y, const vd *x, vd a, unsigned int n)
{
	for (unsigned int i = 0; i < n; i += 8, x += 8, y += 8) {
		vd t[8];

#pragma GCC unroll 8
		for (int k = 0; k < 8; k++)
			t[k] = spu_madd(a, x[k], y[k]);
#pragma GCC unroll 8
		for (int k = 0; k < 8; k++)
			y[k] = t[k];
	}
}

/* y += a x on registers only: no moves for the dfma, which overwrites its addend */
static void peak(vd *y, const vd *x, vd a, unsigned int loops)
{
	vd y0 = y[0], y1 = y[1], y2 = y[2], y3 = y[3], y4 = y[4], y5 = y[5], y6 = y[6], y7 = y[7];
	const vd x0 = x[0], x1 = x[1];

#pragma GCC unroll 4
	for (unsigned int l = 0; l < loops; l++) {
		y0 = spu_madd(a, x0, y0), y1 = spu_madd(a, x1, y1);
		y2 = spu_madd(a, x0, y2), y3 = spu_madd(a, x1, y3);
		y4 = spu_madd(a, x0, y4), y5 = spu_madd(a, x1, y5);
		y6 = spu_madd(a, x0, y6), y7 = spu_madd(a, x1, y7);
	}
	y[0] = y0, y[1] = y1, y[2] = y2, y[3] = y3, y[4] = y4, y[5] = y5, y[6] = y6, y[7] = y7;
}

/* 4x4 elements of C in registers */
static void dgemm(vd *restrict c, const vd *restrict a, const vd *restrict b)
{
	const vector unsigned char lo = { 0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 2, 3, 4, 5, 6, 7 }, hi = spu_or(lo, 8);

	for (int i = 0; i < M; i += 4)
		for (int j = 0; j < M / 2; j += 2) {
			vd s[4][2];

#pragma GCC unroll 4
			for (int r = 0; r < 4; r++)
				s[r][0] = c[(i + r) * M / 2 + j], s[r][1] = c[(i + r) * M / 2 + j + 1];
			for (int k = 0; k < M; k += 2) {
				const vd b00 = b[k * M / 2 + j], b01 = b[k * M / 2 + j + 1];
				const vd b10 = b[(k + 1) * M / 2 + j], b11 = b[(k + 1) * M / 2 + j + 1];

#pragma GCC unroll 4
				for (int r = 0; r < 4; r++) {
					const vd v = a[(i + r) * M / 2 + k / 2];
					const vd v0 = spu_shuffle(v, v, lo), v1 = spu_shuffle(v, v, hi);

					s[r][0] = spu_madd(v1, b10, spu_madd(v0, b00, s[r][0]));
					s[r][1] = spu_madd(v1, b11, spu_madd(v0, b01, s[r][1]));
				}
			}
#pragma GCC unroll 4
			for (int r = 0; r < 4; r++)
				c[(i + r) * M / 2 + j] = s[r][0], c[(i + r) * M / 2 + j + 1] = s[r][1];
		}
}

static void run(struct dp_job *j)
{
	const vd a = spu_splats(j->a);
	const unsigned long long end = j->first + j->n;
	unsigned int l, b = 0;

	if (j->mode == DP_DGEMM_LS) {
		dma_get(x[0], j->x, M * M * 8, 0);
		dma_get(x[1], j->x + M * M * 8, M * M * 8, 0);
		dma_get(y[0], j->y, M * M * 8, 0);
		dma_wait(1);
		for (l = 0; l < j->loops; l++)
			dgemm(y[0], x[0], x[1]);
		dma_put(y[0], j->y, M * M * 8, 0);
		return;
	}
	if (j->mode != DP_DAXPY) {
		dma_get(x[0], j->x, CHUNK * 8, 0);
		dma_get(y[0], j->y, CHUNK * 8, 0);
		dma_wait(1);
		if (j->mode == DP_PEAK)
			peak(y[0], x[0], a, j->loops);
		else for (l = 0; l < j->loops; l++)
			daxpy(y[0], x[0], a, CHUNK / 2);
		dma_put(y[0], j->y, CHUNK * 8, 0);
		return;
	}
	/* vectors are padded to even lengths: DMA in quadwords */
#define VECS(e) (end - (e) < CHUNK ? (unsigned int)(end - (e) + 1) / 2 : CHUNK / 2)
/* the fence keeps y behind the put of the same buffer */
#define GET(e, b) { \
	dma_get(x[b], j->x + (e) * 8, VECS(e) * 16, b); \
	mfc_getf(y[b], j->y + (e) * 8, VECS(e) * 16, b, 0, 0); }
	for (l = 0; l < j->loops; l++) {
		if (j->first < end)
			GET(j->first, b)
		for (unsigned long long e = j->first; e < end; e += CHUNK, b ^= 1) {
			if (e + CHUNK < end)
				GET(e + CHUNK, b ^ 1)
			dma_wait(1 << b);
			daxpy(y[b], x[b], a, VECS(e));
			dma_put(y[b], j->y + e * 8, VECS(e) * 16, b);
		}
		dma_wait(3);
	}
}
