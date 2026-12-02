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

enum { SC_END = 0x0a, SC_FRAME = 0x0d, SC_SEQUENCE = 0x0f };

static unsigned int bit(const uint8_t *p, const uint8_t *end, unsigned int n)
{
	return p + n / 8 < end ? p[n / 8] >> (7 - n % 8) & 1 : 0;
}

/* FCM and PTYPE / FPTYPE are the first bits of the picture header: no emulation prevention yet */
static int picture_type(const struct vc1 *v, const uint8_t *p, const uint8_t *end)
{
	unsigned int n = 0;

	if (v->interlace && bit(p, end, n++) && bit(p, end, n++))
		return bit(p, end, n) ? VC1_B : VC1_REF;	/* field pictures: FPTYPE 4..7 are B / BI */
	if (!bit(p, end, n))					/* 0 P */
		return VC1_REF;
	if (!bit(p, end, n + 1))				/* 10 B */
		return VC1_B;
	if (!bit(p, end, n + 2))				/* 110 I */
		return VC1_REF;
	return bit(p, end, n + 3) ? VC1_REF : VC1_B;		/* 1111 skipped, 1110 BI */
}

int vc1_scan(struct vc1 *v, const uint8_t *data, size_t *size)
{
	const uint8_t *p = data, *end = data + *size;
	int type = VC1_NONE;

	for (; end - p >= 4; p++) {
		if (p[0] || p[1] || p[2] != 1)
			continue;
		if (p[3] == SC_SEQUENCE) {
			/* INTERLACE is bit 41, undo emulation prevention in front of it */
			const uint8_t *q = p + 4;
			uint8_t h[6];
			unsigned int i, zeros = 0;

			for (i = 0; i < sizeof(h) && q < end; q++) {
				if (zeros >= 2 && *q == 3) {
					zeros = 0;
					continue;
				}
				zeros = *q ? 0 : zeros + 1;
				h[i++] = *q;
			}
			v->interlace = bit(h, h + i, 41);
		} else if (p[3] == SC_FRAME && type == VC1_NONE) {
			type = picture_type(v, p + 4, end);
		} else if (p[3] == SC_END) {
			*size = p - data;
			break;
		}
		p += 3;
	}
	return type;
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

int vc1_push(struct vc1 *v, int type, uint64_t pts, int has_pts)
{
	const struct vc1_stamp s = { pts, has_pts, type };
	int ret = 0;

	if (type == VC1_B)
		return put(v, &s);
	if (v->held.type)
		ret = put(v, &v->held);
	v->held = s;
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
	struct vc1_stamp s = { 0, 0, VC1_NONE };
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
