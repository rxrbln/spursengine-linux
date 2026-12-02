// SPDX-License-Identifier: GPL-2.0
/*
 * SPU program: RGBA8 scaler with any separable kernel. The host's tables give
 * every output column and row its first source pixel and 2.14 bit weights;
 * borders are folded into the weights. Columns first (8.6 bit), then rows.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "img_spu.h"

#define V(p, o)	(*(const vec_uchar16 *)((const uint8_t *)(p) + (o)))
#define AHEAD	4
#define NOUT	3
#define TAG_OUT	16
#define TAG_Y	20

struct rowp {
	const uint8_t *p;
	uint32_t pad[2], w;	/* loaded with the pointer */
} __attribute__((aligned(16)));

static const vec_uchar16 u8hi = { 0x80, 0, 0x80, 1, 0x80, 2, 0x80, 3, 0x80, 4, 0x80, 5, 0x80, 6, 0x80, 7 };
static const vec_uchar16 u8lo = { 0x80, 8, 0x80, 9, 0x80, 10, 0x80, 11, 0x80, 12, 0x80, 13, 0x80, 14, 0x80, 15 };
static const vec_uchar16 mid16 = { 1, 2, 17, 18, 5, 6, 21, 22, 9, 10, 25, 26, 13, 14, 29, 30 };

#define LOAD_ROW(k) do {					\
		rw = *(const vec_uint4 *)&rows[k];		\
		EACH(i, 4)					\
			a[i] = V(spu_extract(rw, 0) + x, 16 * i);	\
	} while (0)

/* n source rows of the column filter; sums continue in acc unless first, t is written at the last */
static always_inline void columns(vec_short8 *t, vec_int4 *acc, const struct rowp *rows, uint32_t n, uint32_t bytes,
				  int first, int last)
{
	static const vec_uchar16 low16 = { 14, 15, 14, 15, 14, 15, 14, 15, 14, 15, 14, 15, 14, 15, 14, 15 };
	uint32_t x, k, i;

	for (x = 0; x < bytes; x += 64, t += 8, acc += 16) {
		vec_int4 e[8], o[8];
		vec_uchar16 a[4];
		vec_uint4 rw;

		EACH(i, 8) {
			e[i] = first ? spu_splats(128) : acc[2 * i];
			o[i] = first ? spu_splats(128) : acc[2 * i + 1];
		}
		/* the next row loads under the current one's products; the load behind the last is unused */
		LOAD_ROW(0);
		for (k = 0; k < n; k++) {
			const vec_short8 w = (vec_short8)spu_shuffle(rw, rw, low16);
			vec_short8 s[8];

			EACH(i, 8)
				s[i] = (vec_short8)spu_shuffle(a[i / 2], a[i / 2], i & 1 ? u8lo : u8hi);
			LOAD_ROW(k + 1);
			EACH(i, 8) {
				e[i] = spu_mhhadd(s[i], w, e[i]);
				o[i] = spu_madd(s[i], w, o[i]);
			}
		}
		EACH(i, 8)
			if (last)
				t[i] = (vec_short8)spu_shuffle(e[i], o[i], mid16);
			else
				acc[2 * i] = e[i], acc[2 * i + 1] = o[i];
	}
}

/* sums of one output pixel: e = { r, b, r, b }, o = { g, a, g, a } of even and odd source pixels */
static always_inline void pixel(const uint8_t *rec, const uint8_t *t, uint32_t nq, vec_int4 *e, vec_int4 *o)
{
	const vec_uchar16 p0 = { 0, 1, 0, 1, 0, 1, 0, 1, 2, 3, 2, 3, 2, 3, 2, 3 };
	const uint8_t *const s = t + ((const struct { int32_t v; } __attribute__((aligned(16))) *)rec)->v;
	vec_int4 se = spu_splats(0), so = se;
	uint32_t q;

#pragma GCC unroll 8
	for (q = 0; q < nq; q++) {
		const vec_uchar16 w8 = V(rec, 16 + (q >> 2) * 16);
		const vec_uchar16 pat = (vec_uchar16)spu_add((vec_ushort8)p0, (unsigned short)((q & 3) * 0x404));
		const vec_short8 w = (vec_short8)spu_shuffle(w8, w8, pat), p = *(const vec_short8 *)(s + 16 * q);

		se = spu_mhhadd(p, w, se);
		so = spu_madd(p, w, so);
	}
	*e = se, *o = so;
}

static always_inline void rows_n(uint8_t *dst, const uint8_t *t, const uint8_t *rec, uint32_t recsz,
				 uint32_t n, uint32_t nq)
{
	static const vec_uchar16 w01 = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	static const vec_uchar16 w23 = { 8, 9, 10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29, 30, 31 };
	/* { r b r b } and { g a g a } to r g b a */
	static const vec_uchar16 rgba = { 3, 19, 7, 23, 11, 27, 15, 31, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80 };
	const vec_int4 rnd = spu_splats(1 << 19), top = spu_splats(255);
	uint32_t i;

	for (i = 0; i < n; i += 4, dst += 16, rec += 4 * recsz) {
		vec_int4 e0, e1, e2, e3, o0, o1, o2, o3;

		pixel(rec, t, nq, &e0, &o0);
		pixel(rec + recsz, t, nq, &e1, &o1);
		pixel(rec + 2 * recsz, t, nq, &e2, &o2);
		pixel(rec + 3 * recsz, t, nq, &e3, &o3);
#define SUM2(a, b)	spu_rlmaska(spu_add(spu_add(spu_shuffle(a, b, w01), spu_shuffle(a, b, w23)), rnd), -20)
/* 0..255: above all ones, below 0 */
#define CLAMP(v)	spu_andc(spu_or(v, (vec_int4)spu_cmpgt(v, top)), spu_rlmaska(v, -31))
		e0 = SUM2(e0, e1), o0 = SUM2(o0, o1), e2 = SUM2(e2, e3), o2 = SUM2(o2, o3);
		*(vec_uchar16 *)dst = spu_shuffle(
			spu_shuffle((vec_uchar16)CLAMP(e0), (vec_uchar16)CLAMP(o0), rgba),
			spu_shuffle((vec_uchar16)CLAMP(e2), (vec_uchar16)CLAMP(o2), rgba), w01);
	}
}

static void scale_rows(uint8_t *dst, const uint8_t *t, const uint8_t *rec, uint32_t recsz, uint32_t n, uint32_t nh)
{
	switch (nh) {
	case 4: rows_n(dst, t, rec, recsz, n, 2); break;
	case 6: rows_n(dst, t, rec, recsz, n, 3); break;
	case 8: rows_n(dst, t, rec, recsz, n, 4); break;
	case 10: rows_n(dst, t, rec, recsz, n, 5); break;
	case 12: rows_n(dst, t, rec, recsz, n, 6); break;
	case 14: rows_n(dst, t, rec, recsz, n, 7); break;
	case 16: rows_n(dst, t, rec, recsz, n, 8); break;
	default: rows_n(dst, t, rec, recsz, n, nh / 2);
	}
}

/* the row table through two buffers */
struct ytab {
	uint8_t *buf[2];
	uint64_t ea;
	uint32_t rec, n, total, have;
};

static void ytab_get(struct ytab *t, uint32_t block)
{
	const uint32_t left = t->total - block * t->n, k = left < t->n ? left : t->n;

	if (block * t->n < t->total)
		mfc_get(t->buf[block & 1], t->ea + (uint64_t)block * t->n * t->rec, k * t->rec,
			TAG_Y + (block & 1), 0, 0);
}

static const uint8_t *ytab_rec(struct ytab *t, uint32_t i)
{
	const uint32_t b = i / t->n, o = i % t->n;

	if (!o) {
		if (!i)
			ytab_get(t, 0);
		tag_wait(1 << (TAG_Y + (b & 1)));
		ytab_get(t, b + 1);
	}
	return t->buf[b & 1] + o * t->rec;
}

static uint32_t run_job(const struct img_job *j)
{
	const uint32_t nh = j->nh, nv = j->nv, ny = j->y1 - j->y0, sw = j->w / 4;
	const uint32_t ytabn = 4096 / j->yrec ? 4096 / j->yrec : 1;
	const uint64_t src = EA(j->src), dst = EA(j->dst), xt = EA(j->xtab);
	const uint32_t fix = RUP(nv * (uint32_t)sizeof(struct rowp), 128u) + 2 * RUP(ytabn * j->yrec, 128u);
	struct rowp *const rows = (struct rowp *)arena;
	uint8_t *mem = arena + RUP(nv * (uint32_t)sizeof(struct rowp), 128u), *xrec, *ring, *out[NOUT], *t16;
	struct ytab yt = { .ea = EA(j->ytab), .rec = j->yrec, .n = ytabn, .total = ny };
	uint32_t D, span, NR, x0, i, o = 0;
	vec_int4 *acc;

	if (j->op != IMG_SCALE)
		return IMG_ERR_OP;
	/* widest strip with all rows of a filter in the ring, else a narrow one that refetches them */
	for (D = RUP(j->dst_w, 32u) < 4096 ? RUP(j->dst_w, 32u) : 4096;; D -= 32) {
		uint32_t need, f;

		if (!D)
			return IMG_ERR_LS;
		f = (uint32_t)((uint64_t)(D < j->dst_w ? D : j->dst_w) * sw / j->dst_w) + nh + 4 + 64;
		span = RUP(f < sw ? f : sw, 32u) * 4 + 128;
		if (span > DMA_MAX)
			continue;
		need = fix + RUP(D * j->xrec, 128u) + NOUT * D * 4 + 2 * span + 128;
		if (need + (nv + AHEAD) * span <= sizeof(arena)) {
			NR = nv + AHEAD;
			break;
		}
		need += 4 * span;
		if (D <= 64 && need + 8 * span <= sizeof(arena)) {
			NR = (sizeof(arena) - need) / span & ~1u;
			break;
		}
	}
	for (i = 0; i < 2; i++, mem += RUP(ytabn * j->yrec, 128u))
		yt.buf[i] = mem;
	xrec = mem, mem += RUP(D * j->xrec, 128u);
	for (i = 0; i < NOUT; i++, mem += D * 4)
		out[i] = mem;
	t16 = mem, mem += 2 * span + 128;
	acc = (vec_int4 *)mem;
	if (NR < nv + AHEAD)
		mem += 4 * span;
	ring = mem;

	for (x0 = 0; x0 < j->dst_w; x0 += D) {
		const uint32_t n = j->dst_w - x0 < D ? j->dst_w - x0 : D, n32 = RUP(n, 32u);
		uint32_t sx0, bytes, fetched = 0, y;

		/* the table has records up to a multiple of 32 pixels */
		get_any(xrec, xt + (uint64_t)x0 * j->xrec, RUP(n32 * j->xrec, 128u), TAG_MISC);
		tag_wait(1u << TAG_MISC);
		sx0 = *(uint32_t *)xrec & ~31u;
		bytes = RUP(*(uint32_t *)(xrec + (n - 1) * j->xrec) + nh - sx0, 32u) * 4;
		for (i = 0; i < n32; i++) {
			int32_t *const s = (int32_t *)(xrec + i * j->xrec);

			*s = (*s - (int32_t)sx0) * 8;
		}
		if (j->src_stride - sx0 * 4 < bytes)
			bytes = j->src_stride - sx0 * 4;
		if (bytes > span)
			return IMG_ERR_LS;
		for (y = 0; y < ny; y++) {
			const uint8_t *const rec = ytab_rec(&yt, y);
			const uint32_t sy = *(const uint32_t *)rec - j->src_y0;
			const short *const w = (const short *)(rec + 16);
			const uint64_t ea = src + sx0 * 4;

			if (NR == nv + AHEAD) {
				uint32_t slot, mask = 0;

				if (fetched < sy)
					fetched = sy;
				for (; fetched < j->h && fetched < sy + NR; fetched++) {
					slot = fetched % NR;
					mfc_get(ring + slot * span, ea + fetched * j->src_stride,
						bytes, slot & 15, 0, 0);
				}
				for (i = 0, slot = sy % NR; i < nv; i++, slot = slot + 1 < NR ? slot + 1 : 0) {
					rows[i].p = ring + slot * span;
					rows[i].w = (uint16_t)w[i];
					mask |= 1 << (slot & 15);
				}
				tag_wait(mask);
				columns((vec_short8 *)t16, acc, rows, nv, bytes, 1, 1);
			} else {
				/* two halves of the ring: one fetched, one summed up */
				const uint32_t G = NR / 2;
				uint32_t k, g;

				for (g = 0, k = 0; k < nv; k += G, g ^= 1) {
					const uint32_t c = nv - k < G ? nv - k : G;
					uint32_t f;

					for (f = k ? k + G : 0; f < nv && f < k + 2 * G; f++)
						mfc_get(ring + f % (2 * G) * span, ea + (sy + f) * j->src_stride,
							bytes, f / G & 1, 0, 0);
					tag_wait(1 << g);
					for (i = 0; i < c; i++) {
						rows[i].p = ring + (k + i) % (2 * G) * span;
						rows[i].w = (uint16_t)w[k + i];
					}
					columns((vec_short8 *)t16, acc, rows, c, bytes, !k, k + c == nv);
				}
			}
			tag_wait(1 << (TAG_OUT + o));
			scale_rows(out[o], t16, xrec, j->xrec, n32, nh);
			mfc_put(out[o], dst + y * j->dst_stride + x0 * 4, n32 * 4, TAG_OUT + o, 0, 0);
			o = o + 1 < NOUT ? o + 1 : 0;
		}
		tag_wait(0xffff);
	}
	tag_wait(((1u << NOUT) - 1) << TAG_OUT);
	return IMG_OK;
}
