// SPDX-License-Identifier: GPL-2.0
/*
 * SPU program: separable Gaussian blur (any radius the local store holds) and
 * Sobel edge magnitude of 8-bit images, 16 bytes per vector.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define IMG_STENCIL
#include "img_spu.h"

struct tap {
	vec_short8 w;
	vec_uchar16 lp, rp;	/* alignment of the left and right sample */
	struct { int32_t o; } __attribute__((aligned(16))) lo, ro;
};

static struct tap *taps;
static uint32_t radius, step, margin, work_row;
static uint8_t *work;

#define V(p, o)	(*(const vec_uchar16 *)((const uint8_t *)(p) + (o)))

static const vec_uchar16 u8hi = { 0x80, 0, 0x80, 1, 0x80, 2, 0x80, 3, 0x80, 4, 0x80, 5, 0x80, 6, 0x80, 7 };
static const vec_uchar16 u8lo = { 0x80, 8, 0x80, 9, 0x80, 10, 0x80, 11, 0x80, 12, 0x80, 13, 0x80, 14, 0x80, 15 };
/* bits 23:8 of the even and odd sums */
static const vec_uchar16 mid16 = { 1, 2, 17, 18, 5, 6, 21, 22, 9, 10, 25, 26, 13, 14, 29, 30 };

#define HI(v)	((vec_short8)spu_shuffle(v, v, u8hi))
#define LO(v)	((vec_short8)spu_shuffle(v, v, u8lo))

#define LOAD_V(k) do {									\
		const uint8_t *const pa = mid[-(int)(k)].p + x, *const pb = mid[k].p + x;	\
		EACH(i, 4)									\
			a[i] = V(pa, 16 * i), b[i] = V(pb, 16 * i);				\
	} while (0)
#define LOAD_H(k) do {									\
		const uint8_t *const pl = (const uint8_t *)t + taps[k].lo.o;			\
		const uint8_t *const pr = (const uint8_t *)t + taps[k].ro.o;			\
		EACH(i, 9)									\
			l[i] = V(pl, 16 * i), r[i] = V(pr, 16 * i);				\
	} while (0)

/* columns: u8 rows to 8.6 bit fixed point; 64 bytes at a time hide the latencies */
static void blur_v(vec_short8 *t, const struct rowp *rows, int from, int to)
{
	const struct rowp *const mid = rows + radius;
	int x, i;

	for (x = from; x < to; x += 64, t += 8) {
		const vec_int4 rnd = spu_splats(128);
		vec_int4 e[8], o[8];
		vec_uchar16 a[4], b[4];
		vec_short8 w;
		uint32_t k;

		EACH(i, 4)
			a[i] = V(mid->p, x + 16 * i);
		EACH(i, 8) {
			const vec_short8 p = i & 1 ? LO(a[i / 2]) : HI(a[i / 2]);

			e[i] = spu_add(spu_mule(p, taps[0].w), rnd);
			o[i] = spu_add(spu_mulo(p, taps[0].w), rnd);
		}
		/* the next tap's samples load under the current one's products; the last load is unused */
		w = taps[1].w;
		LOAD_V(1);
		for (k = 1; k <= radius; k++) {
			vec_short8 s[8];

			EACH(i, 8)
				s[i] = i & 1 ? spu_add(LO(a[i / 2]), LO(b[i / 2])) : spu_add(HI(a[i / 2]), HI(b[i / 2]));
			LOAD_V(k + 1);
			EACH(i, 8) {
				e[i] = spu_mhhadd(s[i], w, e[i]);
				o[i] = spu_madd(s[i], w, o[i]);
			}
			w = taps[k + 1].w;
		}
		EACH(i, 8)
			t[i] = (vec_short8)spu_shuffle(e[i], o[i], mid16);
	}
}

/* rows: 8.6 bit to u8 */
static void blur_h(uint8_t *dst, const short *t, uint32_t n)
{
	static const vec_uchar16 top8 = { 0, 16, 4, 20, 8, 24, 12, 28, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80 };
	static const vec_uchar16 two8 = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	const vec_int4 rnd = spu_splats(1 << 19);
	uint32_t x, i;

	for (x = 0; x < n; x += 64, dst += 64, t += 64) {
		const vec_short8 *const c = (const vec_short8 *)t;
		vec_int4 e[8], o[8];
		vec_uchar16 l[9], r[9];
		uint32_t k;

		EACH(i, 8) {
			e[i] = spu_add(spu_mule(c[i], taps[0].w), rnd);
			o[i] = spu_add(spu_mulo(c[i], taps[0].w), rnd);
		}
		LOAD_H(1);
		for (k = 1; k <= radius; k++) {
			const struct tap *const p = taps + k;
			vec_short8 s[8];

			EACH(i, 8)
				s[i] = spu_add((vec_short8)spu_shuffle(l[i], l[i + 1], p->lp),
					       (vec_short8)spu_shuffle(r[i], r[i + 1], p->rp));
			LOAD_H(k + 1);
			EACH(i, 8) {
				e[i] = spu_mhhadd(s[i], p->w, e[i]);
				o[i] = spu_madd(s[i], p->w, o[i]);
			}
		}
#define U8(i)	spu_shuffle((vec_uchar16)spu_sl(e[i], 4), (vec_uchar16)spu_sl(o[i], 4), top8)
		EACH(i, 4)
			((vec_uchar16 *)dst)[i] = spu_shuffle(U8(2 * i), U8(2 * i + 1), two8);
	}
}

static void blur_row(uint8_t *dst, const struct rowp *rows, unsigned int n)
{
	const uint32_t m = RUP(margin, 64u);
	short *const t = (short *)work;

	blur_v((vec_short8 *)t, rows, -(int)m, n + m);
	blur_h(dst, t + m, n);
}

/* min(255, |gx| + |gy|) */
static void sobel_row(uint8_t *dst, const struct rowp *rows, unsigned int n)
{
	static const vec_uchar16 low8 = { 1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31 };
	const vec_uchar16 lp = align_pat(-2 * (int)step), rp = align_pat(2 * step);
	const vec_short8 zero = spu_splats((short)0), top = spu_splats((short)255);
	vec_short8 s[4], d[4];	/* column sums and differences of x - 8 .. x + 24 */
	int x;

#define COL(i, o, half) do {									\
		const vec_short8 a = half(V(rows[0].p, o)), b = half(V(rows[1].p, o)), c = half(V(rows[2].p, o)); \
		s[i] = spu_add(spu_add(a, c), spu_add(b, b));					\
		d[i] = spu_sub(c, a);								\
	} while (0)
#define SH(v, i, p)	((vec_short8)spu_shuffle(v[i], v[(i) + 1], p))
#define ABS(v)		spu_sel(v, spu_sub(zero, v), spu_cmpgt(zero, v))
#define GRAD(g, i) do {										\
		const vec_short8 gx = spu_sub(SH(s, i, rp), SH(s, (i) - 1, lp));		\
		const vec_short8 gy = spu_add(spu_add(SH(d, i, rp), SH(d, (i) - 1, lp)), spu_add(d[i], d[i])); \
		g = spu_add(ABS(gx), ABS(gy));							\
		g = spu_or(g, (vec_short8)spu_cmpgt(g, top));					\
	} while (0)
	COL(0, -16, LO);
	COL(1, 0, HI);
	for (x = 0; x < (int)n; x += 16) {
		vec_short8 g0, g1;

		COL(2, x, LO);
		COL(3, x + 16, HI);
		GRAD(g0, 1);
		GRAD(g1, 2);
		*(vec_uchar16 *)(dst + x) = (vec_uchar16)spu_shuffle(g0, g1, low8);
		s[0] = s[2], s[1] = s[3], d[0] = d[2], d[1] = d[3];
	}
}

static uint32_t run_job(const struct img_job *j)
{
	uint8_t *mem = arena;
	uint32_t k;

	radius = j->radius;
	step = j->step;
	margin = radius * step;
	if (j->op == IMG_SOBEL)
		return stencil_run(j, mem, sizeof(arena), step, 1, 0, 0, 0, sobel_row);
	if (j->op != IMG_BLUR)
		return IMG_ERR_OP;
	if ((radius + 2) * sizeof(struct tap) + j->tab_bytes > sizeof(arena))
		return IMG_ERR_LS;
	taps = (struct tap *)mem;
	mem += RUP((radius + 2) * sizeof(struct tap), 128u);
	get_any(mem, EA(j->tab), j->tab_bytes, TAG_MISC);
	tag_wait(1u << TAG_MISC);
	for (k = 0; k <= radius; k++) {
		const int o = 2 * step * k;

		taps[k].w = spu_splats(((const short *)mem)[k]);
		taps[k].lo.o = -o & ~15, taps[k].lp = align_pat(-o);
		taps[k].ro.o = o & ~15, taps[k].rp = align_pat(o);
	}
	return stencil_run(j, mem, arena + sizeof(arena) - mem, margin, radius, 2, &work, &work_row, blur_row);
}
