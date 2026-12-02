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
	int has_pts, type;
};

struct vc1 {
	int interlace;			/* of the current sequence header */
	unsigned int refs;		/* reference pictures since the start, up to 2 */
	/* time stamps in display order, the last reference picture apart */
	struct vc1_stamp *q, held;
	unsigned int n, alloc;
};

/* scan an access unit: its picture type, *size without a trailing end of sequence code */
int vc1_scan(struct vc1 *v, const uint8_t *data, size_t *size);
/* enter a fed picture, -ENOMEM */
int vc1_push(struct vc1 *v, int type, uint64_t pts, int has_pts);
/* end of stream: the last reference picture is displayed, the next stream starts anew */
int vc1_flush(struct vc1 *v);
/* the stamp of the next displayed picture, type VC1_NONE: none */
struct vc1_stamp vc1_pop(struct vc1 *v, int type);

#endif
