/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SpursEngine VA-API driver: the stream headers rebuilt from VA-API state.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VA_BITSTREAM_H
#define SPURS_VA_BITSTREAM_H

#include <stddef.h>
#include <stdint.h>
#include <va/va.h>

#define H264_MAX_DPB	16

/* growable byte buffer, err set once an allocation failed */
struct bytes {
	uint8_t *p;
	size_t n, alloc;
	int err;
};

void bytes_put(struct bytes *b, const void *data, size_t n);
void bytes_copy(struct bytes *dst, const struct bytes *src);
int bytes_equal(const struct bytes *a, const struct bytes *b);
void bytes_free(struct bytes *b);

/* H.264 */
struct h264_slice_header {
	unsigned int nal_type, slice_type, pps_id;
	int override;		/* num_ref_idx_active_override_flag */
};

int h264_parse_slice(const uint8_t *nal, size_t size, const VAPictureParameterBufferH264 *p,
		     struct h264_slice_header *h);
int h264_needs_high(const VAPictureParameterBufferH264 *p, const VAIQMatrixBufferH264 *iq);
unsigned int h264_dpb_frames(const VAPictureParameterBufferH264 *p);
void h264_put_sps(struct bytes *out, const VAPictureParameterBufferH264 *p, unsigned int profile_idc,
		  unsigned int reorder);
void h264_put_pps(struct bytes *out, const VAPictureParameterBufferH264 *p, const VAIQMatrixBufferH264 *iq,
		  unsigned int pps_id, unsigned int l0_default, unsigned int l1_default);

/* MPEG-2, matrices in zigzag order as VA-API passes them */
extern const uint8_t mpeg2_default_intra[64], mpeg2_default_non_intra[64];

void mpeg2_put_sequence(struct bytes *out, unsigned int width, unsigned int height);
void mpeg2_put_picture(struct bytes *out, const VAPictureParameterBufferMPEG2 *p,
		       unsigned int temporal_reference);
void mpeg2_put_quant(struct bytes *out, const uint8_t *intra, const uint8_t *non_intra);

/* VC-1 Advanced Profile */
void vc1_put_headers(struct bytes *out, const VAPictureParameterBufferVC1 *p, int postprocflag);

#endif
