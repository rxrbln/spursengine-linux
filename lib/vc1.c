// SPDX-License-Identifier: GPL-2.0
/*
 * VC-1 Advanced Profile access units (SMPTE 421M annex E start codes).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "vc1.h"

enum { SC_END = 0x0a, SC_FRAME = 0x0d, SC_ENTRY = 0x0e, SC_SEQUENCE = 0x0f };

struct bits {
	const uint8_t *p, *end;
	unsigned int left, zeros;	/* bits left in *p, zero bytes in front of it */
};

static void bits_init(struct bits *b, const uint8_t *p, const uint8_t *end)
{
	b->p = p;
	b->end = end;
	b->left = 8;
	b->zeros = 0;
}

/* without the emulation prevention bytes, zeros behind the end */
static unsigned int get(struct bits *b, unsigned int n)
{
	unsigned int v = 0;

	while (n--) {
		if (!b->left) {
			b->zeros = b->p < b->end && !*b->p ? b->zeros + 1 : 0;
			b->p++;
			if (b->zeros >= 2 && b->p < b->end && *b->p == 3) {
				b->p++;
				b->zeros = 0;
			}
			b->left = 8;
		}
		b->left--;
		v = v << 1 | (b->p < b->end ? *b->p >> b->left & 1 : 0);
	}
	return v;
}

static void parse_sequence(struct vc1_headers *h, struct bits *b)
{
	h->valid = 0;
	get(b, 15);			/* profile, level, colour difference, rate for post-processing */
	h->postproc = get(b, 1);
	get(b, 12);
	h->height = 2 * get(b, 12) + 2;
	h->pulldown = get(b, 1);
	h->interlace = get(b, 1);
	h->tfcntr = get(b, 1);
	h->finterp = get(b, 1);
	get(b, 1);
	h->psf = get(b, 1);
	if (get(b, 1)) {		/* display extension */
		get(b, 28);
		if (get(b, 1) && get(b, 4) == 15)
			get(b, 16);
		if (get(b, 1))
			get(b, get(b, 1) ? 16 : 12);
		if (get(b, 1))
			get(b, 24);
	}
	h->buckets = get(b, 1) ? get(b, 5) : 0;	/* HRD, their rates follow */
}

static void parse_entry(struct vc1_headers *h, struct bits *b)
{
	unsigned int i;

	get(b, 2);
	h->panscan = get(b, 1);
	get(b, 3);
	h->extended_mv = get(b, 1);
	h->dquant = get(b, 2);
	h->vstransform = get(b, 1);
	get(b, 1);
	h->quantizer = get(b, 2);
	for (i = 0; i < h->buckets; i++)
		get(b, 8);
	if (get(b, 1)) {
		get(b, 12);
		h->height = 2 * get(b, 12) + 2;
	}
	h->valid = 1;
}

static int picture_type(const struct vc1 *v, struct bits *b)
{
	if (v->h.interlace && get(b, 1) && get(b, 1))
		return get(b, 1) ? VC1_B : VC1_REF;	/* field pictures: FPTYPE 4..7 are B / BI */
	if (!get(b, 1))					/* 0 P */
		return VC1_REF;
	if (!get(b, 1))					/* 10 B */
		return VC1_B;
	if (!get(b, 1))					/* 110 I */
		return VC1_REF;
	return get(b, 1) ? VC1_REF : VC1_B;		/* 1111 skipped, 1110 BI */
}

int vc1_scan(struct vc1 *v, const uint8_t *data, size_t *size)
{
	const uint8_t *p = data, *end = data + *size;
	int type = VC1_NONE;
	struct bits b;

	for (; end - p >= 4; p++) {
		if (p[0] || p[1] || p[2] != 1)
			continue;
		bits_init(&b, p + 4, end);
		if (p[3] == SC_SEQUENCE) {
			parse_sequence(&v->h, &b);
		} else if (p[3] == SC_ENTRY) {
			parse_entry(&v->h, &b);
		} else if (p[3] == SC_FRAME && type == VC1_NONE) {
			type = picture_type(v, &b);
		} else if (p[3] == SC_END) {
			*size = p - data;
			break;
		}
		p += 3;
	}
	return type;
}

static void put_bits(uint8_t *w, unsigned int *q, unsigned int n, unsigned int v)
{
	for (; n--; ++*q)
		if (n < 32 && v >> n & 1)
			w[*q >> 3] |= 0x80 >> (*q & 7);
}

size_t vc1_filler(const struct vc1 *v, uint8_t out[VC1_FILLER_MAX])
{
	const struct vc1_headers *h = &v->h;
	uint8_t w[VC1_FILLER_MAX / 2] = { 0 };
	unsigned int q = 0, i, zeros = 0, n = 4, rows = (h->height + 15) / 16;

	if (!h->valid || v->refs < 2 || rows > 68)
		return 0;
	put_bits(w, &q, !!h->interlace, 0);	/* FCM: progressive */
	put_bits(w, &q, 2, 2);			/* PTYPE: B */
	put_bits(w, &q, h->tfcntr ? 8 : 0, 0);
	if (h->pulldown)			/* RPTFRM or TFF, RFF */
		put_bits(w, &q, 2, !h->interlace || h->psf ? 0 : 2);
	put_bits(w, &q, !!h->panscan, 0);
	put_bits(w, &q, 1 + !!h->interlace + !!h->finterp, 0);	/* RNDCTRL, UVSAMP, INTERPFRM */
	put_bits(w, &q, 3, 0);			/* BFRACTION 1/2 */
	put_bits(w, &q, 5, 10);			/* PQINDEX */
	put_bits(w, &q, h->quantizer == 1, 0);	/* PQUANTIZER */
	put_bits(w, &q, h->postproc ? 2 : 0, 0);
	put_bits(w, &q, !!h->extended_mv, 0);	/* MVRANGE */
	put_bits(w, &q, 1, 1);			/* MVMODE: 1 MV */
	for (i = 0; i < 2; i++) {		/* DIRECTMB, SKIPMB: all set, as inverted empty rows */
		put_bits(w, &q, 1, 1);
		put_bits(w, &q, 3, 2);
		put_bits(w, &q, rows, 0);
	}
	put_bits(w, &q, 4, 0);			/* MVTAB, CBPTAB */
	if (h->dquant)				/* PQDIFF or DQUANTFRM */
		put_bits(w, &q, h->dquant == 2 ? 3 : 1, 0);
	put_bits(w, &q, !!h->vstransform, 0);	/* TTMBF */
	put_bits(w, &q, 2, 0);			/* TRANSACFRM, TRANSDCTAB */
	put_bits(w, &q, 1, 1);			/* stop bit */

	out[0] = out[1] = 0;
	out[2] = 1;
	out[3] = SC_FRAME;
	for (i = 0; i < (q + 7) / 8; i++) {
		if (zeros >= 2 && w[i] <= 3) {
			out[n++] = 3;
			zeros = 0;
		}
		out[n++] = w[i];
		zeros = w[i] ? 0 : zeros + 1;
	}
	return n;
}

static int put(struct vc1 *v, const struct vc1_stamp *s)
{
	if (v->n == v->alloc) {
		unsigned int n = v->alloc ? 2 * v->alloc : 16;
		void *q = realloc(v->q, n * sizeof(*v->q));

		if (!q)
			return -ENOMEM;
		v->q = q;
		v->alloc = n;
	}
	v->q[v->n++] = *s;
	return 0;
}

int vc1_push(struct vc1 *v, const struct vc1_stamp *s)
{
	int ret = 0;

	if (s->type == VC1_B)
		return put(v, s);
	if (v->held.type)
		ret = put(v, &v->held);
	v->held = *s;
	if (v->refs < 2)
		v->refs++;
	return ret;
}

int vc1_flush(struct vc1 *v)
{
	int ret = v->held.type ? put(v, &v->held) : 0;

	v->held.type = VC1_NONE;
	v->refs = 0;
	return ret;
}

/* a picture the decoder dropped leaves its stamp in front of the one of the right type */
struct vc1_stamp vc1_pop(struct vc1 *v, int type)
{
	struct vc1_stamp s = { 0, 0, VC1_NONE, 0 };
	unsigned int i;

	for (i = 0; i < v->n && v->q[i].type != type; i++)
		;
	if (i == v->n)
		return s;
	s = v->q[i++];
	v->n -= i;
	memmove(v->q, v->q + i, v->n * sizeof(*v->q));
	return s;
}
