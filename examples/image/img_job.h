/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Job blocks of the image examples, shared by the hosts and the SPU programs.
 * Big-endian 32-bit words only, EAs as { high, low }.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef IMG_JOB_H
#define IMG_JOB_H

#include <stdint.h>

enum { IMG_BLUR = 1, IMG_SOBEL, IMG_MEDIAN, IMG_BILATERAL, IMG_SCALE };
enum { IMG_OK = 0, IMG_ERR_OP = 1, IMG_ERR_LS = 2 };

struct img_job {
	uint32_t src[2], dst[2], tab[2], stat[2];	/* dst: first row of this job */
	uint32_t op, seq;
	uint32_t w, h;			/* source: bytes per row, rows */
	uint32_t src_stride, dst_stride;	/* multiples of 128 */
	uint32_t y0, y1;		/* output rows */
	uint32_t step, radius;		/* stencils: bytes per pixel, window */
	uint32_t tab_bytes, ntaps, nclass, nlut;	/* bilateral */
	uint32_t dst_w, src_y0;		/* scaler: pixels, first row of the source buffer */
	uint32_t nh, nv, xrec, yrec;	/* scaler: taps and record bytes */
	uint32_t xtab[2], ytab[2];
};

/* SPU decrementer ticks */
struct img_stat {
	uint32_t seq, status, ticks, dma_wait, pad[28];
};

/* scaler table record: start, then s16 weights, both 16-byte aligned */
#define IMG_REC(taps)	(16 + (((taps) * 2 + 15) & ~15u))

#endif
