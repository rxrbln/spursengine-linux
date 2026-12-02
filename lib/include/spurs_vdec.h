/* SPDX-License-Identifier: GPL-2.0 */
/*
 * libspurs hardware video decoding (MPEG-2, H.264, VC-1) on the SpursEngine.
 *
 * Access units go in, each with an optional 33-bit PTS; NV12 pictures come
 * out in display order carrying the PTS of their access unit. The card's
 * SPU control program converts the decoder's tiled frames, so the host
 * only copies finished pictures.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VDEC_H
#define SPURS_VDEC_H

#include "spurs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SPURS_VDEC_MPEG2	1
#define SPURS_VDEC_H264		2
#define SPURS_VDEC_VC1		3	/* Advanced Profile */

struct spurs_vdec;

struct spurs_vdec_picture {
	uint32_t slot;			/* card output slot, ~0 = picture lost */
	uint32_t width, height;		/* visible size (H.264: cropped) */
	uint32_t crop_left, crop_top;	/* H.264 crop already applied */
	uint32_t pitch, uv_offset;	/* NV12 layout in the slot */
	uint64_t pts;
	int has_pts;
	int progressive, top_field_first, frame_lost;
	uint8_t sideinfo[0x180];	/* the decoder's record, big-endian words */
};

struct spurs_vdec_config {
	int codec;
	uint32_t input_size;		/* card input ring, 0 = 4 MiB */
	uint32_t slots;			/* card output pictures, 0 = 4 */
	int start_any_i;		/* H.264: start at any I picture, not only IDR / recovery point */
	/* largest picture the stream may have, 0 = 1920 x 1088: sizes the decoder service and the slots */
	uint32_t max_width, max_height;
};

/*
 * One stream per decoder unit (H.264 or VC-1 / MPEG-2) on the card: -EBUSY when another session has it.
 * Card memory limits the streams too: size the decoder with max_width / max_height.
 */
int spurs_vdec_open(struct spurs *s, const struct spurs_vdec_config *cfg, struct spurs_vdec **out);
void spurs_vdec_close(struct spurs_vdec *d);

/* one access unit (MPEG-2 / VC-1 from its first start code, H.264 Annex B NAL units) */
int spurs_vdec_feed(struct spurs_vdec *d, const void *data, size_t size, uint64_t pts, int has_pts);
/*
 * VC-1: the decoder outputs a picture only 3 access units later. This feeds n
 * B pictures without data, whose output is dropped, to get pictures out with
 * nothing more to feed yet; the last reference picture needs the next one or a
 * flush. -ENOTSUP: another codec, or fewer than 2 reference pictures so far.
 */
int spurs_vdec_push_out(struct spurs_vdec *d, unsigned int n);
/* end of stream: the decoder outputs everything held, then reports the end */
int spurs_vdec_flush(struct spurs_vdec *d);

/*
 * Next decoded picture: 0 picture, 1 end of stream (after a flush),
 * -ETIMEDOUT, or another negative error. timeout_ms < 0 waits forever.
 */
int spurs_vdec_get_picture(struct spurs_vdec *d, int timeout_ms, struct spurs_vdec_picture *pic);
/* copy the picture into NV12 planes of the caller */
int spurs_vdec_read_picture(struct spurs_vdec *d, const struct spurs_vdec_picture *pic,
			    uint8_t *y, size_t y_pitch, uint8_t *uv, size_t uv_pitch);
/* give the slot back to the card */
int spurs_vdec_release_picture(struct spurs_vdec *d, const struct spurs_vdec_picture *pic);

/* the decoder firmware version, 0 until the card reported it */
uint64_t spurs_vdec_version(struct spurs_vdec *d);

#ifdef __cplusplus
}
#endif

#endif
