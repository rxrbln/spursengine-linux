/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Protocol between libspurs (host) and the SPU decoder control program
 * vdec.elf. All words big-endian (SPU native).
 *
 * The host writes access units, each one PES packet, into the input ring
 * (card memory) and announces them with VDEC_CMD_DATA. The SPU program
 * feeds them to the hardware decoder service, converts each decoded picture
 * from the decoder's tiled frame memory into an NV12 output slot and reports
 * it with VDEC_EVT_PICTURE; the host reads the slot and gives it back with
 * VDEC_CMD_RELEASE.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VDEC_PROTO_H
#define SPURS_VDEC_PROTO_H

#define VDEC_CODEC_MPEG2	1
#define VDEC_CODEC_H264		2
#define VDEC_CODEC_VC1		3

/*
 * Thread arguments, words of r3..r5:
 * r3 { codec, command queue, event queue, start parameter }
 * r4 { input ring EA, input ring size, output EA, slot size }
 * r5 { slot count, maximum width, maximum height, 0 }
 */
#define VDEC_ARG_WORDS		12

/* host -> SPU, 16 bytes */
/* [1] bytes written in total (mod 2^32), [2] end of stream; VC-1: one command per access unit */
#define VDEC_CMD_DATA		1
#define VDEC_CMD_RELEASE	2	/* [1] slot */
#define VDEC_CMD_QUIT		3
#define VDEC_CMD_SIZE		16
/* VC-1: access units written but not consumed, at most one less */
#define VDEC_MAX_UNITS		256

/* SPU -> host */
#define VDEC_EVT_READY		1
#define VDEC_EVT_CONSUMED	2	/* [1] bytes consumed in total (mod 2^32) */
#define VDEC_EVT_PICTURE	3	/* [1] slot, [2] pitch, [3] UV offset, [4] width, [5] height, +0x20 side info */
#define VDEC_EVT_END		4	/* everything up to the end of stream is out */
#define VDEC_EVT_STATUS		5	/* [1] decoder status type (2 = warning), [2] data */
#define VDEC_EVT_VERSION	6	/* [1] [2] decoder firmware version */
#define VDEC_EVT_ERROR		7	/* [1] program error, [2] SP3 result; the program ends */
#define VDEC_EVT_HDR		0x20
#define VDEC_SIDEINFO_SIZE	0x180
#define VDEC_EVT_SIZE		(VDEC_EVT_HDR + VDEC_SIDEINFO_SIZE)

/* VDEC_EVT_ERROR codes */
#define VDEC_ERR_ARGS		1
#define VDEC_ERR_CREATE		2
#define VDEC_ERR_MAP		3
#define VDEC_ERR_QUEUE		4
#define VDEC_ERR_PROTOCOL	5
#define VDEC_ERR_DECODER	6	/* stop status from the decoder */

/* input ring and output slots: offsets and sizes in multiples of 128 */
#define VDEC_ALIGN		128

/* side info record fields (docs/codecs.md) */
#define VDEC_SI_FRAME_LOST	0x0c
#define VDEC_SI_WIDTH		0x24
#define VDEC_SI_HEIGHT		0x28
#define VDEC_SI_CROP_LEFT	0x2c
#define VDEC_SI_CROP_RIGHT	0x38
#define VDEC_SI_CROP_TOP	0x44
#define VDEC_SI_CROP_BOTTOM	0x50
#define VDEC_SI_PROGRESSIVE_SEQ	0xc0
#define VDEC_SI_PROGRESSIVE	0xc4
#define VDEC_SI_TFF		0xc8
#define VDEC_SI_TYPE		0xd0	/* VC-1: 1 I, 2 P, 3 B */
#define VDEC_SI_TYPE_B		3
#define VDEC_SI_PTS_HI		0xdc	/* bit 0 PTS bit 32; VDEC_SI_NONE: no PTS */
#define VDEC_SI_PTS_LO		0xe0
#define VDEC_SI_NONE		0x7fffffff

#endif
