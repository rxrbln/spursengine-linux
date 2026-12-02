/* SPDX-License-Identifier: GPL-2.0 */
/*
 * H.264 field pairs coded top field first, displayed bottom field first.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_H264_BFF_H
#define SPURS_H264_BFF_H

#include <stddef.h>
#include <stdint.h>

/* what the last SPS said */
struct h264_bff {
	int valid;
	unsigned int frame_num_bits, poc_bits;
};

/*
 * A coded frame of two field access units, the second from *field_size on:
 * *data is replaced by a new malloc'd one. -EPROTO: not such a stream.
 */
int h264_bff_rewrite(struct h264_bff *h, uint8_t **data, size_t *size, size_t *field_size);

#endif
