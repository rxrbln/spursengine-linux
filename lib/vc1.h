/* SPDX-License-Identifier: GPL-2.0 */
/*
 * VC-1 Advanced Profile access units: picture type and display order of the
 * time stamps, which the card's VC-1 decoder does not pass through.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VC1_H
#define SPURS_VC1_H

#include <stddef.h>
#include <stdint.h>

enum { VC1_NONE, VC1_REF, VC1_B };

struct vc1_stamp {
	uint64_t pts;
	int has_pts, type, filler;
};

/* sequence header and entry point fields the picture headers depend on */
struct vc1_headers {
	int valid;
	unsigned int postproc, height, pulldown, interlace, tfcntr, finterp, psf, buckets;
	unsigned int panscan, extended_mv, dquant, vstransform, quantizer;
};

struct vc1 {
	struct vc1_headers h;
	unsigned int refs;		/* reference pictures since the start, up to 2 */
	/* time stamps in display order, the last reference picture apart */
	struct vc1_stamp *q, held;
	unsigned int n, alloc;
};

#define VC1_FILLER_MAX	64

/* scan an access unit: its picture type, *size without a trailing end of sequence code */
int vc1_scan(struct vc1 *v, const uint8_t *data, size_t *size);
/* a B picture without any data: every macroblock direct and skipped; 0: none possible yet */
size_t vc1_filler(const struct vc1 *v, uint8_t out[VC1_FILLER_MAX]);
/* enter a fed picture, -ENOMEM */
int vc1_push(struct vc1 *v, const struct vc1_stamp *s);
/* end of stream: the last reference picture is displayed, the next stream starts anew */
int vc1_flush(struct vc1 *v);
/* the stamp of the next displayed picture, type VC1_NONE: none */
struct vc1_stamp vc1_pop(struct vc1 *v, int type);

#endif
