/* SPDX-License-Identifier: GPL-2.0 */
/*
 * libspurs hardware video encoding (MPEG-2, H.264) on the SpursEngine.
 *
 * Pictures (I420 or NV12) go in with a PTS in display order; coded pictures
 * come out in coding order as elementary stream packets (H.264 Annex B,
 * MPEG-2 video) with PTS and DTS. The card's SPU control program converts
 * the pictures into the encoder's macroblock format.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VENC_H
#define SPURS_VENC_H

#include "spurs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SPURS_VENC_MPEG2	1
#define SPURS_VENC_H264		2

#define SPURS_VENC_I420		1
#define SPURS_VENC_NV12		2

struct spurs_venc;

struct spurs_venc_config {
	int codec;
	uint32_t width, height;		/* even; 320..1920 x 240..1088, MPEG-2 width a multiple of 16 */
	uint32_t fps_num, fps_den;	/* MPEG-2: the 8 standard rates; H.264 also 1..60 and 7.5, 6.25, 12.5, ... */
	int format;			/* input SPURS_VENC_I420 (0) or SPURS_VENC_NV12 */
	int vbr;			/* 0 CBR, 1 VBR */
	uint32_t bitrate;		/* average, kbit/s, 0 = from the picture rate */
	uint32_t max_bitrate;		/* VBR peak, kbit/s, 0 = 1.5 x average */
	uint32_t gop;			/* I picture distance, multiple of bframes + 1, 0 = 15 */
	uint32_t bframes;		/* B pictures between references, 0..2 */
	uint32_t idr_interval;		/* H.264: pictures between IDR, multiple of gop, 0 = gop */
	int profile;			/* H.264 profile_idc 66, 77, 100 (0 = 100) */
	int level;			/* H.264 level_idc, MPEG-2 level 8 ML, 6 High-1440, 4 High; 0 = smallest fitting */
	int cavlc;			/* H.264: CAVLC instead of CABAC (Baseline always) */
	int closed_gop;			/* MPEG-2 */
	int intra_dc_precision;		/* MPEG-2: 0..2 = 8..10 bit */
	/*
	 * H.264 field pictures (height a multiple of 4, above 288; bottom field first without
	 * B pictures is coded top field first, displayed bottom first), MPEG-2 interlaced frame pictures (an even number of macroblock rows)
	 */
	int interlaced;
	int bottom_field_first;
	int aspect;			/* display aspect: 0 square pixels, 2 4:3, 3 16:9 */
	uint32_t slots;			/* card input pictures, 0 = 3 */
	uint32_t output_size;		/* card output ring, at least 2 MiB, 0 = 4 MiB */
};

struct spurs_venc_frame {
	const uint8_t *data[3];		/* Y, Cb, Cr (I420) or Y, CbCr (NV12) */
	size_t pitch[3];
	int64_t pts;
};

struct spurs_venc_packet {
	uint8_t *data;			/* malloc'd, spurs_venc_packet_free() */
	size_t size;
	size_t field_size;		/* H.264 interlaced: bytes of the first field picture, else 0 */
	int64_t pts, dts;		/* dts: pts of the coding position, delayed by one picture with B pictures */
	uint32_t number;		/* input picture number since the stream start */
	char type;			/* 'I', 'P', 'B', 0 = not found */
	int keyframe;			/* H.264 IDR, MPEG-2 I picture */
	uint32_t completion[32];	/* the encoder's completion message */
};

/* the firmware runs one encoder (H.264 or MPEG-2) at a time: -EBUSY while another session encodes */
int spurs_venc_open(struct spurs *s, const struct spurs_venc_config *cfg, struct spurs_venc **out);
void spurs_venc_close(struct spurs_venc *e);

/* one picture; blocks while every card input slot is in use or the previous stream is still ending (one caller thread) */
int spurs_venc_encode(struct spurs_venc *e, const struct spurs_venc_frame *f);
/* end of stream: everything sent is coded, then get_packet reports the end;
 * a stream needs at least 4 pictures, shorter ones end without output (hardware, measured) */
int spurs_venc_flush(struct spurs_venc *e);
/* 0 packet, 1 end of stream (after a flush), -ETIMEDOUT or another error; timeout_ms < 0 waits forever */
int spurs_venc_get_packet(struct spurs_venc *e, int timeout_ms, struct spurs_venc_packet *p);
void spurs_venc_packet_free(struct spurs_venc_packet *p);

/* the encoder firmware version, 0 until the card reported it */
uint64_t spurs_venc_version(struct spurs_venc *e);
/* the encoder service's create reply (17 words) */
void spurs_venc_service_info(struct spurs_venc *e, uint32_t reply[17]);
/* encoder status messages received (word 3 << 32 | word 4 of the last), 0 = none */
unsigned int spurs_venc_status(struct spurs_venc *e, uint64_t *last);

#ifdef __cplusplus
}
#endif

#endif
