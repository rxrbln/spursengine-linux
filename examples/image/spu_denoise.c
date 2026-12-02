// SPDX-License-Identifier: GPL-2.0
/*
 * SPU program: median (3x3, 5x5, 7x7) and bilateral filter (round window up
 * to radius 9) of 8-bit images; integer arithmetic only, so the result is exact.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define IMG_STENCIL
#include "img_spu.h"

#define V(p, o)	(*(const vec_uchar16 *)((const uint8_t *)(p) + (o)))

static uint32_t step, ntaps, nlut;

/* Forgetful selection: drop the smallest and the largest of the elements so far, add the next one. */
static always_inline void median_n(uint8_t *dst, const struct rowp *rows, unsigned int n, int r)
{
	const int d = 2 * r + 1;
	vec_uchar16 pat[7];
	int x, i;

#pragma GCC unroll 8
	for (i = 0; i < d; i++)
		pat[i] = align_pat((i - r) * (int)step);
	for (x = 0; x < (int)n; x += 16) {
		vec_uchar16 a[26], e[7 * 7];
		int k = d * d / 2 + 2, next = k;

#pragma GCC unroll 8
		for (i = 0; i < d; i++) {
			int c;
#pragma GCC unroll 8
			for (c = 0; c < d; c++) {
				const uint8_t *const p = rows[i].p + x + (c - r) * (int)step;

				e[i * d + c] = spu_shuffle(V(p, 0), V(p, 16), pat[c]);
			}
		}
#pragma GCC unroll 32
		for (i = 0; i < k; i++)
			a[i] = e[i];
/* p <= q afterwards */
#define XCHG(p, q) do {							\
		const vec_uchar16 gt = spu_cmpgt(p, q), lo = spu_sel(p, q, gt); \
		q = spu_sel(q, p, gt), p = lo;				\
	} while (0)
#pragma GCC unroll 32
		for (; k > 3; k--) {
			const int h = k / 2;

#pragma GCC unroll 16
			for (i = 0; i < h; i++)
				XCHG(a[i], a[k - 1 - i]);
			if (k & 1)
				XCHG(a[0], a[h]);
#pragma GCC unroll 16
			for (i = 1; i < h; i++)
				XCHG(a[0], a[i]);
#pragma GCC unroll 16
			for (i = h; i < k - 1; i++)
				XCHG(a[i], a[k - 1]);
			a[0] = e[next++];
		}
		XCHG(a[0], a[1]);
		XCHG(a[1], a[2]);
		XCHG(a[0], a[1]);
		*(vec_uchar16 *)(dst + x) = a[1];
	}
}

static void median3_row(uint8_t *dst, const struct rowp *rows, unsigned int n) { median_n(dst, rows, n, 1); }
static void median5_row(uint8_t *dst, const struct rowp *rows, unsigned int n) { median_n(dst, rows, n, 2); }
static void median7_row(uint8_t *dst, const struct rowp *rows, unsigned int n) { median_n(dst, rows, n, 3); }

/* one window position: row, byte offset, alignment, weight by difference */
struct btap {
	struct { const uint8_t *v; } __attribute__((aligned(16))) p;	/* first sample of the current row */
	struct { int32_t v; } __attribute__((aligned(16))) row, off;
	struct { const vec_uchar16 *v; } __attribute__((aligned(16))) lut;
	vec_uchar16 pat;
};

static struct btap *btaps;

static const vec_uchar16 u8hi = { 0x80, 0, 0x80, 1, 0x80, 2, 0x80, 3, 0x80, 4, 0x80, 5, 0x80, 6, 0x80, 7 };
static const vec_uchar16 u8lo = { 0x80, 8, 0x80, 9, 0x80, 10, 0x80, 11, 0x80, 12, 0x80, 13, 0x80, 14, 0x80, 15 };

/* 16 table bytes by difference; groups: 32-byte parts used, entries behind them are 0 */
static always_inline vec_uchar16 lut(const vec_uchar16 *t, vec_uchar16 d, int groups)
{
	const vec_uchar16 i = spu_and(d, 0x1f);
	const vec_uchar16 b5 = spu_cmpgt(spu_splats((signed char)0), (vec_char16)spu_sl((vec_ushort8)d, 2));
	const vec_uchar16 b6 = spu_cmpgt(spu_splats((signed char)0), (vec_char16)spu_sl((vec_ushort8)d, 1));
	vec_uchar16 r = spu_sel(spu_shuffle(t[0], t[1], i), spu_shuffle(t[2], t[3], i), b5);

	if (groups == 2)
		return spu_andc(r, spu_cmpgt(d, 63));
	r = spu_sel(r, spu_sel(spu_shuffle(t[4], t[5], i), spu_shuffle(t[6], t[7], i), b5), b6);
	if (groups == 4)
		return spu_andc(r, spu_cmpgt(d, 127));
	return spu_sel(r, spu_sel(spu_sel(spu_shuffle(t[8], t[9], i), spu_shuffle(t[10], t[11], i), b5),
				  spu_sel(spu_shuffle(t[12], t[13], i), spu_shuffle(t[14], t[15], i), b5), b6),
		       spu_cmpgt(d, 127));
}

/* (num + den / 2) / den, den < 2^16, quotient < 2^8 */
static always_inline vec_uint4 div4(vec_uint4 num, vec_uint4 den)
{
	const vec_uint4 n = spu_add(num, spu_rlmask(den, -1)), one = spu_splats(1u);
	const vec_float4 f = spu_convtf(den, 0), e = spu_re(f);
	const vec_float4 rec = spu_madd(spu_nmsub(f, e, spu_splats(1.0f)), e, e);
	vec_uint4 q = spu_convtu(spu_mul(spu_convtf(n, 0), rec), 0);
	const vec_int4 rem = (vec_int4)spu_sub(n, spu_mulo((vec_ushort8)q, (vec_ushort8)den));

	q = spu_sel(q, spu_sub(q, one), spu_cmpgt(spu_splats(0), rem));
	return spu_sel(q, spu_add(q, one), spu_cmpgt(rem, (vec_int4)spu_sub(den, one)));
}

struct acc {
	vec_uint4 e0, o0, e1, o1;	/* weighted sum */
	vec_ushort8 d0, d1;		/* sum of the weights */
};

static always_inline void tap16(struct acc *a, vec_uchar16 c, vec_uchar16 p, const vec_uchar16 *t, int groups)
{
	const vec_uchar16 w = lut(t, spu_absd(c, p), groups);
	const vec_ushort8 w0 = (vec_ushort8)spu_shuffle(w, w, u8hi), w1 = (vec_ushort8)spu_shuffle(w, w, u8lo);
	const vec_ushort8 p0 = (vec_ushort8)spu_shuffle(p, p, u8hi), p1 = (vec_ushort8)spu_shuffle(p, p, u8lo);

	a->d0 = spu_add(a->d0, w0);
	a->d1 = spu_add(a->d1, w1);
	a->e0 = spu_mhhadd(p0, w0, a->e0);
	a->e1 = spu_mhhadd(p1, w1, a->e1);
	a->o0 = (vec_uint4)spu_madd((vec_short8)p0, (vec_short8)w0, (vec_int4)a->o0);
	a->o1 = (vec_uint4)spu_madd((vec_short8)p1, (vec_short8)w1, (vec_int4)a->o1);
}

static always_inline vec_uchar16 finish16(const struct acc *a)
{
	static const vec_uchar16 pack = { 3, 19, 7, 23, 11, 27, 15, 31, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80 };
	static const vec_uchar16 two8 = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	const vec_uint4 m = spu_splats(0xffffu);
	const vec_uint4 q0 = div4(a->e0, spu_rlmask((vec_uint4)a->d0, -16)), q1 = div4(a->o0, spu_and((vec_uint4)a->d0, m));
	const vec_uint4 q2 = div4(a->e1, spu_rlmask((vec_uint4)a->d1, -16)), q3 = div4(a->o1, spu_and((vec_uint4)a->d1, m));

	return spu_shuffle(spu_shuffle((vec_uchar16)q0, (vec_uchar16)q1, pack),
			   spu_shuffle((vec_uchar16)q2, (vec_uchar16)q3, pack), two8);
}

static always_inline void bilateral_n(uint8_t *dst, const struct rowp *rows, unsigned int n, int groups)
{
	const uint8_t *const mid = rows[btaps[0].row.v].p;
	unsigned int x, k, i;

	for (k = 0; k < ntaps; k++)
		btaps[k].p.v = rows[btaps[k].row.v].p + btaps[k].off.v;
	for (x = 0; x < n; x += 64) {
		struct acc a[4] = {};
		vec_uchar16 c[4], q[5];

		EACH(i, 4)
			c[i] = V(mid, x + 16 * i);
		for (k = 0; k < ntaps; k++) {
			const struct btap *const t = btaps + k;
			const uint8_t *const p = t->p.v + x;

			EACH(i, 5)
				q[i] = V(p, 16 * i);
			EACH(i, 4)
				tap16(a + i, c[i], spu_shuffle(q[i], q[i + 1], t->pat), t->lut.v, groups);
		}
		EACH(i, 4)
			*(vec_uchar16 *)(dst + x + 16 * i) = finish16(a + i);
	}
}

static void bilateral2_row(uint8_t *dst, const struct rowp *rows, unsigned int n) { bilateral_n(dst, rows, n, 2); }
static void bilateral4_row(uint8_t *dst, const struct rowp *rows, unsigned int n) { bilateral_n(dst, rows, n, 4); }
static void bilateral8_row(uint8_t *dst, const struct rowp *rows, unsigned int n) { bilateral_n(dst, rows, n, 8); }

static uint32_t run_job(const struct img_job *j)
{
	uint8_t *mem = arena;
	const int32_t *pos;
	uint32_t k;

	step = j->step;
	if (j->op == IMG_MEDIAN) {
		static const row_fn fn[] = { median3_row, median5_row, median7_row };

		if (j->radius < 1 || j->radius > 3)
			return IMG_ERR_OP;
		return stencil_run(j, mem, sizeof(arena), j->radius * step, j->radius, 0, 0, 0, fn[j->radius - 1]);
	}
	if (j->op != IMG_BILATERAL)
		return IMG_ERR_OP;
	ntaps = j->ntaps;
	nlut = j->nlut;
	if (ntaps * sizeof(struct btap) + j->tab_bytes > sizeof(arena) / 2)
		return IMG_ERR_LS;
	btaps = (struct btap *)mem;
	mem += RUP(ntaps * sizeof(struct btap), 128u);
	get_any(mem, EA(j->tab), j->tab_bytes, TAG_MISC);
	tag_wait(1u << TAG_MISC);
	/* 256-byte weight tables by spatial class, then { row, x offset, class, 0 } of every tap */
	pos = (const int32_t *)(mem + 256 * j->nclass);
	for (k = 0; k < ntaps; k++, pos += 4) {
		const int o = pos[1] * (int)step;

		btaps[k].row.v = pos[0] + j->radius;
		btaps[k].off.v = o & ~15;
		btaps[k].pat = align_pat(o);
		btaps[k].lut.v = (const vec_uchar16 *)(mem + 256 * pos[2]);
	}
	mem += j->tab_bytes;
	return stencil_run(j, mem, arena + sizeof(arena) - mem, j->radius * step, j->radius, 0, 0, 0,
			   nlut <= 64 ? bilateral2_row : nlut <= 128 ? bilateral4_row : bilateral8_row);
}
