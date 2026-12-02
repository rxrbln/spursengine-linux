// SPDX-License-Identifier: GPL-2.0
/*
 * SPE side of the all-pairs n-body simulation: the forces of a block of
 * particles from all particles, streamed through the local store, then
 * the leapfrog update of the block.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_job.h"
#include "nbody.h"

#define NI	1024		/* particles updated per block */
#define NJ	512		/* source particles per DMA */
#define NS	64		/* sources per plain partial sum: the SPU truncates, long sums get too small */
#define VG	(NBODY_GRAIN / 4)
#define TAG_J	0		/* and 1 */
#define TAG_I	2

static struct nbody_job job ALIGNED;
static vec_float4 jbuf[2][NJ] ALIGNED;
static vec_float4 pos[NI] ALIGNED, vel[NI] ALIGNED;
static vec_float4 px[NI / 4], py[NI / 4], pz[NI / 4];
static vec_float4 ax[NI / 4], ay[NI / 4], az[NI / 4];
static vec_float4 ex[NI / 4], ey[NI / 4], ez[NI / 4];	/* their rounding errors */

static const vec_uchar16 splat0 = { 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 };
static const vec_uchar16 splat1 = { 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7 };
static const vec_uchar16 splat2 = { 8, 9, 10, 11, 8, 9, 10, 11, 8, 9, 10, 11, 8, 9, 10, 11 };
static const vec_uchar16 splat3 = { 12, 13, 14, 15, 12, 13, 14, 15, 12, 13, 14, 15, 12, 13, 14, 15 };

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

/* compensated (Kahan) addition */
static inline void add(vec_float4 *sum, vec_float4 *err, vec_float4 v)
{
	const vec_float4 y = spu_sub(v, *err), t = spu_add(*sum, y);

	*err = spu_sub(spu_sub(t, *sum), y);
	*sum = t;
}

/* a + b rounded to nearest: truncation in every step would take energy out */
static inline vec_float4 add_nearest(vec_float4 a, vec_float4 b)
{
	const vec_float4 t = spu_add(a, b), e = spu_add(spu_sub(a, t), b);

	return spu_add(t, spu_add(e, e));
}

/* one grain of particles against nj <= NS sources */
static void interact(u32 g, const vec_float4 *restrict src, u32 nj)
{
	const vec_float4 eps2 = S(job.eps2), c3 = S(1.5f), one = S(1);
	vec_float4 sx[VG], sy[VG], sz[VG], x[VG], y[VG], z[VG];
	u32 j, v;

#pragma GCC unroll 8
	for (v = 0; v < VG; v++) {
		x[v] = px[g + v], y[v] = py[g + v], z[v] = pz[g + v];
		sx[v] = sy[v] = sz[v] = S(0);
	}
	for (j = 0; j < nj; j++) {
		const vec_float4 p = src[j];
		const vec_float4 jx = spu_shuffle(p, p, splat0), jy = spu_shuffle(p, p, splat1);
		const vec_float4 jz = spu_shuffle(p, p, splat2), jm = spu_shuffle(p, p, splat3);

#pragma GCC unroll 8
		for (v = 0; v < VG; v++) {
			const vec_float4 dx = spu_sub(jx, x[v]), dy = spu_sub(jy, y[v]), dz = spu_sub(jz, z[v]);
			const vec_float4 r2 = spu_madd(dx, dx, spu_madd(dy, dy, spu_madd(dz, dz, eps2)));
			/* e = r2^-1/2 to 12 bits, e^3 corrected for d = 1 - r2 e^2 */
			const vec_float4 e = spu_rsqrte(r2), e2 = spu_mul(e, e);
			const vec_float4 d = spu_nmsub(r2, e2, one);
			const vec_float4 k = spu_mul(spu_mul(spu_mul(jm, e), e2), spu_madd(d, c3, one));

			sx[v] = spu_madd(k, dx, sx[v]);
			sy[v] = spu_madd(k, dy, sy[v]);
			sz[v] = spu_madd(k, dz, sz[v]);
		}
	}
#pragma GCC unroll 8
	for (v = 0; v < VG; v++) {
		add(&ax[g + v], &ex[g + v], sx[v]);
		add(&ay[g + v], &ey[g + v], sy[v]);
		add(&az[g + v], &ez[g + v], sz[v]);
	}
}

static void get_sources(u32 b, u64 ea, u32 j)
{
	const u32 n = job.n - j < NJ ? job.n - j : NJ;

	mfc_get(jbuf[b], ea + j * 16ull, n * 16, TAG_J + b, 0, 0);
}

static void block(u32 first, u32 n, u32 s, float kick, float drift)
{
	const u64 src = job.pos[s & 1], dst = job.pos[~s & 1];
	u32 i, j, k, b = 0;

	mfc_get(pos, src + first * 16ull, n * 16, TAG_I, 0, 0);
	mfc_get(vel, job.vel + first * 16ull, n * 16, TAG_I, 0, 0);
	get_sources(0, src, 0);
	dma_wait(1 << TAG_I);
	for (i = 0; i < n; i += 4) {
		vec_float4 x = pos[i], y = pos[i + 1], z = pos[i + 2], m = pos[i + 3];

		transpose(&x, &y, &z, &m);
		px[i / 4] = x, py[i / 4] = y, pz[i / 4] = z;
		ax[i / 4] = ay[i / 4] = az[i / 4] = S(0);
		ex[i / 4] = ey[i / 4] = ez[i / 4] = S(0);
	}
	for (j = 0; j < job.n; j += NJ, b ^= 1) {
		const u32 nj = job.n - j < NJ ? job.n - j : NJ;

		if (j + NJ < job.n)
			get_sources(b ^ 1, src, j + NJ);
		dma_wait(1 << (TAG_J + b));
		for (i = 0; i < n; i += NBODY_GRAIN)
			for (k = 0; k < nj; k += NS)
				interact(i / 4, jbuf[b] + k, nj - k < NS ? nj - k : NS);
	}
	for (i = 0; i < n; i += 4) {
		vec_float4 a[4] = { ax[i / 4], ay[i / 4], az[i / 4], S(0) };

		transpose(a, a + 1, a + 2, a + 3);
#pragma GCC unroll 4
		for (j = 0; j < 4; j++) {
			/* the 4th element of a and vel is 0: the mass stays */
			vel[i + j] = add_nearest(vel[i + j], spu_mul(a[j], S(kick)));
			pos[i + j] = add_nearest(pos[i + j], spu_mul(vel[i + j], S(drift)));
		}
	}
	mfc_put(vel, job.vel + first * 16ull, n * 16, TAG_I, 0, 0);
	if (drift)
		mfc_put(pos, dst + first * 16ull, n * 16, TAG_I, 0, 0);
	dma_wait(1 << TAG_I);
}

int main(void)
{
	u64 ea;

	while ((ea = job_wait())) {
		struct barrier sync;
		u32 s, i;

		mfc_get(&job, ea, sizeof(job), TAG_I, 0, 0);
		dma_wait(1 << TAG_I);
		spu_write_decrementer(~0u);
		sync = (struct barrier){ job.sync, job.self, job.nspe, 0 };
		for (s = 0; s <= job.steps; s++) {
			const int last = s == job.steps;
			const float kick = s && !last ? job.dt : job.dt * 0.5f;

			for (i = 0; i < job.count; i += NI)
				block(job.first + i, job.count - i < NI ? job.count - i : NI, s, kick,
				      last ? 0 : job.dt);
			barrier(&sync);
		}
		job.ticks = ~spu_read_decrementer();
		mfc_put(&job, ea, sizeof(job), TAG_I, 0, 0);
		dma_wait(1 << TAG_I);
		spu_write_out_intr_mbox(1);
	}
	return 0;
}
