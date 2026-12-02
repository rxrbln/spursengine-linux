// SPDX-License-Identifier: GPL-2.0
/*
 * SPE side of the D2Q9 lattice Boltzmann solver. The grid stays in main
 * memory. A sweep runs up to LBM_KMAX time steps: strips of up to STRIP
 * cells stream through the local store row by row, each stage computes
 * one step one row behind the stage before. The rows and cells around the
 * SPE's part are read from the grid of the last sweep and computed again,
 * so the SPEs only meet at the barrier after each sweep.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_job.h"
#include "lbm.h"

#define STRIP	256				/* cells, 8 DMA lines */
#define HALO	LBM_GRAIN			/* cells read on each side, KMAX are needed */
#define PV	((STRIP + 2 * HALO) / 4)	/* most vectors of a plane in the local store */
#define HV	(HALO / 4)
#define RIN	5				/* input rows: 3 in use, 2 on the way */
#define RMASK	8				/* wall rows: input .. last stage */
#define UNROLL	4				/* vectors at once, divides the ranges of step_row */
#define TAG_IN	0				/* .. RIN - 1 */
#define TAG_OUT	8				/* and 9 */
#define TAG_MISC 10

struct row { vec_float4 f[9 * PV]; };

static struct lbm_job job ALIGNED;
static struct row in[RIN] ALIGNED;
static struct row stage[LBM_KMAX - 1][3] ALIGNED;
static vec_float4 out[2][9 * STRIP / 4] ALIGNED;
static vec_uint4 mask[RMASK][PV] ALIGNED;
static mfc_list_element_t list_in[RIN][27], list_mask[RIN][3], list_out[2][9];

static const vec_uchar16 prev1 = { 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27 };
static const vec_uchar16 next1 = { 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19 };

/* constants of the collision */
struct coll { vec_float4 one, c3, c45, c15, o, gx, gy, w0, w1, w5; };

/* f_i streamed into a cell, 4 cells: new f_i */
static inline void collide(const struct coll *k, const vec_float4 *f, vec_uint4 w, vec_float4 *d)
{
	const vec_float4 s57 = spu_add(f[5], f[7]), s68 = spu_add(f[6], f[8]);
	const vec_float4 d57 = spu_sub(f[5], f[7]), d68 = spu_sub(f[6], f[8]);
	const vec_float4 dr = spu_add(spu_add(spu_add(f[1], f[3]), spu_add(f[2], f[4])),
				      spu_add(f[0], spu_add(s57, s68)));
	const vec_float4 jx = spu_add(spu_sub(f[1], f[3]), spu_sub(d57, d68));
	const vec_float4 jy = spu_add(spu_sub(f[2], f[4]), spu_add(d57, d68));
	const vec_float4 rho = spu_add(dr, k->one), r0 = spu_re(rho);
	const vec_float4 inv = spu_madd(spu_nmsub(rho, r0, k->one), r0, r0);
	const vec_float4 ux = spu_madd(jx, inv, k->gx), uy = spu_madd(jy, inv, k->gy);
	const vec_float4 p = spu_add(ux, uy), m = spu_sub(uy, ux);
	const vec_float4 x2 = spu_mul(ux, ux), y2 = spu_mul(uy, uy);
	const vec_float4 a = spu_nmsub(spu_mul(rho, k->c15), spu_add(x2, y2), dr);
	const vec_float4 b = spu_mul(rho, k->c3), c = spu_mul(rho, k->c45);
	const vec_float4 ex = spu_madd(c, x2, a), ey = spu_madd(c, y2, a);
	const vec_float4 ep = spu_madd(c, spu_mul(p, p), a), em = spu_madd(c, spu_mul(m, m), a);
	const vec_float4 bx = spu_mul(b, ux), by = spu_mul(b, uy), bp = spu_mul(b, p), bm = spu_mul(b, m);

	/* walls send everything back */
#define NEW(i, back, wi, e)	d[i] = spu_sel(spu_madd(wi, e, spu_mul(k->o, f[i])), f[back], w)
	NEW(0, 0, k->w0, a);
	NEW(1, 3, k->w1, spu_add(ex, bx));
	NEW(3, 1, k->w1, spu_sub(ex, bx));
	NEW(2, 4, k->w1, spu_add(ey, by));
	NEW(4, 2, k->w1, spu_sub(ey, by));
	NEW(5, 7, k->w5, spu_add(ep, bp));
	NEW(7, 5, k->w5, spu_sub(ep, bp));
	NEW(6, 8, k->w5, spu_add(em, bm));
	NEW(8, 6, k->w5, spu_sub(em, bm));
}

/* one time step of a row: vectors v0 .. v1 of the planes (stride ps); d: stride ds, vector v at d[v - d0] */
static void step_row(vec_float4 *restrict d, u32 ds, u32 d0, u32 ps, const vec_float4 *restrict below,
		     const vec_float4 *restrict at, const vec_float4 *restrict above,
		     const vec_uint4 *restrict wall, u32 v0, u32 v1)
{
	const struct coll k = { S(1), S(3), S(4.5f), S(1.5f), S(1 - job.omega), S(job.gx), S(job.gy),
		S(job.omega * (4 / 9.0f)), S(job.omega / 9), S(job.omega / 36) };
	u32 v, u, i;

#define LEFT(p, i)	spu_shuffle((p)[(i) * ps + v + u - 1], (p)[(i) * ps + v + u], prev1)
#define RIGHT(p, i)	spu_shuffle((p)[(i) * ps + v + u], (p)[(i) * ps + v + u + 1], next1)

	/* loads, computing and stores apart, so that the compiler interleaves the vectors */
	for (v = v0; v < v1; v += UNROLL) {
		vec_float4 f[UNROLL][9], g[UNROLL][9];

#pragma GCC unroll 8
		for (u = 0; u < UNROLL; u++) {
			f[u][0] = at[v + u];
			f[u][1] = LEFT(at, 1);
			f[u][2] = below[2 * ps + v + u];
			f[u][3] = RIGHT(at, 3);
			f[u][4] = above[4 * ps + v + u];
			f[u][5] = LEFT(below, 5);
			f[u][6] = RIGHT(below, 6);
			f[u][7] = RIGHT(above, 7);
			f[u][8] = LEFT(above, 8);
		}
#pragma GCC unroll 8
		for (u = 0; u < UNROLL; u++)
			collide(&k, f[u], wall[v + u], g[u]);
#pragma GCC unroll 8
		for (u = 0; u < UNROLL; u++)
#pragma GCC unroll 9
			for (i = 0; i < 9; i++)
				d[i * ds + v + u - d0] = g[u][i];
	}
}

/* list of nplanes rows of nx words at ea: cells x - HALO .. x + w + HALO, periodic */
static u32 make_list(mfc_list_element_t *l, u32 eal, u32 nplanes, u32 x, u32 w)
{
	const u32 nx = job.nx;
	u32 i, n = 0;

	for (i = 0; i < nplanes; i++, eal += nx * 4) {
		const u32 left = x ? HALO : 0, right = x + w < nx ? HALO : 0;

		if (!left)
			l[n++] = (mfc_list_element_t){ .size = HALO * 4, .eal = eal + (nx - HALO) * 4 };
		l[n++] = (mfc_list_element_t){ .size = (left + w + right) * 4, .eal = eal + (x - left) * 4 };
		if (!right)
			l[n++] = (mfc_list_element_t){ .size = HALO * 4, .eal = eal };
	}
	return n;
}

static u32 wrap(int y)
{
	const int ny = job.ny;

	while (y < 0)
		y += ny;
	while (y >= ny)
		y -= ny;
	return y;
}

static void get_row(u64 grid, int y, u32 x, u32 w, u32 idx)
{
	const u32 b = idx % RIN, r = wrap(y);
	const u64 ea = grid + (u64)r * job.nx * 36, es = job.solid + (u64)r * job.nx * 4;
	u32 n = make_list(list_in[b], (u32)ea, 9, x, w);

	dma_wait(1 << (TAG_IN + b));
	mfc_getl(in[b].f, ea, list_in[b], n * 8, TAG_IN + b, 0, 0);
	n = make_list(list_mask[b], (u32)es, 1, x, w);
	mfc_getl(mask[idx % RMASK], es, list_mask[b], n * 8, TAG_IN + b, 0, 0);
}

/* k steps of the strip x .. x + w, rows y0 .. y1 */
static void sweep(u64 from, u64 to, u32 x, u32 w, u32 k)
{
	const int y0 = job.y0, y1 = job.y1, rows = y1 - y0 + 2 * k;
	const u32 v0 = HV, v1 = HV + w / 4, ps = v1 + HV;	/* the lists leave no gaps */
	int i;	/* input row, y0 - k + i of the grid; stage s is s rows behind */
	u32 s, j;

	for (i = 0; i < 2 && i < rows; i++)
		get_row(from, y0 - (int)k + i, x, w, i);
	for (i = 0; i < rows; i++) {
		dma_wait(1 << (TAG_IN + i % RIN));
		if (i + 2 < rows)
			get_row(from, y0 - (int)k + i + 2, x, w, i + 2);
		for (s = 1; s <= k; s++) {
			const int r = i - (int)s;

			if (r < (int)s || r >= rows - (int)s)
				continue;

			const struct row *src = s == 1 ? in : stage[s - 2];
			const u32 m = s == 1 ? RIN : 3;
			const vec_float4 *below = src[(r - 1) % m].f, *at = src[r % m].f, *above = src[(r + 1) % m].f;

			if (s < k) {
				step_row(stage[s - 1][r % 3].f, ps, 0, ps, below, at, above, mask[r % RMASK],
					v0 - 2, v1 + 2);	/* a whole number of UNROLL */
				continue;
			}

			const u32 b = r & 1, y = y0 + r - k;
			const u64 ea = to + (u64)y * job.nx * 36;

			dma_wait(1 << (TAG_OUT + b));
			step_row(out[b], w / 4, v0, ps, below, at, above, mask[r % RMASK], v0, v1);
			for (j = 0; j < 9; j++)
				list_out[b][j] = (mfc_list_element_t){ .size = w * 4,
					.eal = (u32)ea + (j * job.nx + x) * 4 };
			mfc_putl(out[b], ea, list_out[b], 9 * 8, TAG_OUT + b, 0, 0);
		}
	}
	dma_wait(3 << TAG_OUT);
}

int main(void)
{
	u64 ea;

	while ((ea = job_wait())) {
		struct barrier sync;
		u32 done, x, n = 0;

		mfc_get(&job, ea, sizeof(job), TAG_MISC, 0, 0);
		dma_wait(1 << TAG_MISC);
		spu_write_decrementer(~0u);
		sync = (struct barrier){ job.sync, job.self, job.nspe, 0 };
		for (done = 0; done < job.steps; n++) {
			const u32 k = job.steps - done < job.per_sweep ? job.steps - done : job.per_sweep;

			if (job.y1 > job.y0)
				for (x = 0; x < job.nx; x += STRIP)
					sweep(job.grid[n & 1], job.grid[~n & 1], x,
					      job.nx - x < STRIP ? job.nx - x : STRIP, k);
			barrier(&sync);
			done += k;
		}
		job.ticks = ~spu_read_decrementer();
		mfc_put(&job, ea, sizeof(job), TAG_MISC, 0, 0);
		dma_wait(1 << TAG_MISC);
		spu_write_out_intr_mbox(1);
	}
	return 0;
}
