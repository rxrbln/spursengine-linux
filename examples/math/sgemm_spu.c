// SPDX-License-Identifier: GPL-2.0
/*
 * Single precision C += A B on 64x64 tiles in card memory.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define MATH_JOB sgemm_job
#include "math_spu.h"

#define T SGEMM_TILE
#define V (T / 4)

typedef vector float vf;

static const vector unsigned char splat[4] = {
	{ 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 },
	{ 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7 },
	{ 8, 9, 10, 11, 8, 9, 10, 11, 8, 9, 10, 11, 8, 9, 10, 11 },
	{ 12, 13, 14, 15, 12, 13, 14, 15, 12, 13, 14, 15, 12, 13, 14, 15 },
};

#define R4(X, ...) X(0, __VA_ARGS__) X(1, __VA_ARGS__) X(2, __VA_ARGS__) X(3, __VA_ARGS__)

/* splats of 4x4 elements of A (q: x) and 4 rows of 16 elements of B (q: b) */
#define GET_ROW(r, q, pa, pb) { \
	const vf x = (pa)[r * V]; \
	q##x##r##0 = spu_shuffle(x, x, s0); q##x##r##1 = spu_shuffle(x, x, s1); \
	q##x##r##2 = spu_shuffle(x, x, s2); q##x##r##3 = spu_shuffle(x, x, s3); \
	q##b##r##0 = (pb)[r * V]; q##b##r##1 = (pb)[r * V + 1]; \
	q##b##r##2 = (pb)[r * V + 2]; q##b##r##3 = (pb)[r * V + 3]; }
#define DECL_ROW(r, q) vf q##x##r##0, q##x##r##1, q##x##r##2, q##x##r##3, \
			  q##b##r##0, q##b##r##1, q##b##r##2, q##b##r##3;
#define COPY_ROW(r, d, q) \
	d##x##r##0 = q##x##r##0; d##x##r##1 = q##x##r##1; d##x##r##2 = q##x##r##2; d##x##r##3 = q##x##r##3; \
	d##b##r##0 = q##b##r##0; d##b##r##1 = q##b##r##1; d##b##r##2 = q##b##r##2; d##b##r##3 = q##b##r##3;
#define FMA_ROW(r, c, q, k) \
	c##r##0 = spu_madd(q##x##r##k, q##b##k##0, c##r##0); c##r##1 = spu_madd(q##x##r##k, q##b##k##1, c##r##1); \
	c##r##2 = spu_madd(q##x##r##k, q##b##k##2, c##r##2); c##r##3 = spu_madd(q##x##r##k, q##b##k##3, c##r##3);
#define FMA(c, q) R4(FMA_ROW, c, q, 0) R4(FMA_ROW, c, q, 1) R4(FMA_ROW, c, q, 2) R4(FMA_ROW, c, q, 3)
#define DECL_C(r, d) vf d##r##0, d##r##1, d##r##2, d##r##3;
#define LOAD_C(r, d, p) d##r##0 = (p)[r * V]; d##r##1 = (p)[r * V + 1]; d##r##2 = (p)[r * V + 2]; d##r##3 = (p)[r * V + 3];
#define STORE_C(r, d, p) (p)[r * V] = d##r##0; (p)[r * V + 1] = d##r##1; (p)[r * V + 2] = d##r##2; (p)[r * V + 3] = d##r##3;

/* 8 k: the operands p are loaded, load those of the next 8 k from na, nb */
#define STEP8(c, pa, pb, na, nb) { \
	R4(DECL_ROW, q) \
	R4(DECL_ROW, n) \
	R4(GET_ROW, q, (pa) + 1, (pb) + 4 * V) \
	FMA(c, p) \
	R4(GET_ROW, n, na, nb) \
	FMA(c, q) \
	R4(COPY_ROW, p, n) }

/* 4x16 elements of C in c; loads the first operands and the elements (d) of the next block */
#define BLOCK(c, d) { \
	const vf *pa = na, *pb = nb; \
	vf *const pc = nc; \
	for (int k = V / 4 - 1; k; k--) { \
		STEP8(c, pa, pb, pa + 2, pb + 8 * V) \
		STEP8(c, pa + 2, pb + 8 * V, pa + 4, pb + 16 * V) \
		pa += 4; \
		pb += 16 * V; \
	} \
	STEP8(c, pa, pb, pa + 2, pb + 8 * V) \
	pa += 2; \
	pb += 8 * V; \
	const vector signed int o = spu_add(base, *next++); \
	na = (const vf *)spu_extract(o, 0); \
	nb = (const vf *)spu_extract(o, 1); \
	nc = (vf *)spu_extract(o, 2); \
	R4(LOAD_C, d, nc) \
	STEP8(c, pa, pb, na, nb) \
	R4(STORE_C, c, pc) }

/* byte offsets of the A, B and C blocks t + 1 */
static vector signed int block[T];

static void kernel_init(void)
{
	for (int t = 0; t < T; t++) {
		const int i = (t + 1) / 4, j = (t + 1) % 4;

		block[t] = (vector signed int) { i * T * 16, j * 64, i * T * 16 + j * 64, 0 };
	}
}

/*
 * 4x16 elements of C stay in registers: per 4 k 64 fma (even pipe) against
 * 36 loads and shuffles (odd pipe). Software pipelined: every step loads the
 * operands of the next one, the last of a block those of the next block (after
 * the last block that reads behind the tiles and is dropped).
 */
static void kernel(vf *nc, const vf *na, const vf *nb)
{
	const vector unsigned char s0 = splat[0], s1 = splat[1], s2 = splat[2], s3 = splat[3];
	const vector signed int base = { (int)na, (int)nb, (int)nc, 0 };
	R4(DECL_ROW, p)
	R4(DECL_C, c)
	R4(DECL_C, d)

	R4(GET_ROW, p, na, nb)
	R4(LOAD_C, c, nc)
	for (const vector signed int *next = block; next < block + T;) {
		BLOCK(c, d)
		BLOCK(d, c)
	}
}

static vf a[2][T * V] ALIGNED, b[2][T * V] ALIGNED, c[2][T * V] ALIGNED;

/* tags 0, 1: the A and B tiles of the buffer pair; 2, 3: the C tiles */
static void get_ab(const struct sgemm_job *j, unsigned int t, unsigned int k, unsigned int buf)
{
	const unsigned int row = t / j->nt, col = t % j->nt;

	mfc_get(a[buf], j->a + (unsigned long long)(row * j->kt + k) * SGEMM_TILE_BYTES, SGEMM_TILE_BYTES, buf, 0, 0);
	mfc_get(b[buf], j->b + (unsigned long long)(k * j->nt + col) * SGEMM_TILE_BYTES, SGEMM_TILE_BYTES, buf, 0, 0);
}

static void run(struct sgemm_job *j)
{
	const unsigned int end = j->mt * j->nt;
	unsigned int n = 0, cb = 0, t, k;

	kernel_init();
	if (j->loops) {
		for (n = 0; n < j->loops; n++)
			kernel(c[0], a[0], b[0]);
		return;
	}
#define C_EA(t) (j->c + (unsigned long long)(t) * SGEMM_TILE_BYTES)
	if (j->first >= end)
		return;
	get_ab(j, j->first, 0, 0);
	mfc_get(c[0], C_EA(j->first), SGEMM_TILE_BYTES, 2, 0, 0);
	if (j->first + j->step < end)
		mfc_get(c[1], C_EA(j->first + j->step), SGEMM_TILE_BYTES, 3, 0, 0);
	for (t = j->first; t < end; t += j->step, cb ^= 1) {
		for (k = 0; k < j->kt; k++, n ^= 1) {
			if (k + 1 < j->kt)
				get_ab(j, t, k + 1, n ^ 1);
			else if (t + j->step < end)
				get_ab(j, t + j->step, 0, n ^ 1);
			dma_wait(1 << n | (k ? 0 : 4 << cb));
			kernel(c[cb], a[n], b[n]);
		}
		mfc_put(c[cb], C_EA(t), SGEMM_TILE_BYTES, 2 + cb, 0, 0);
		if (t + 2 * j->step < end)
			mfc_getf(c[cb], C_EA(t + 2 * j->step), SGEMM_TILE_BYTES, 2 + cb, 0, 0);
	}
}
