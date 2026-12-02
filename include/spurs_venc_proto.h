/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Protocol between libspurs (host) and the SPU encoder control program
 * venc.elf. All words big-endian (SPU native).
 *
 * The host writes the parameter area (geometry, the encoder's init side
 * info and frame side info template) and the input pictures, each padded
 * to the coded size, into slots of the input memory and announces them with
 * VENC_CMD_PICTURE. The SPU program answers the encoder's transfer requests
 * by converting a slot into the encoder's macroblock format, hands the slot
 * back with VENC_EVT_TAKEN, copies each coded picture from the stream memory
 * into the host's output ring and reports it with VENC_EVT_PACKET.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VENC_PROTO_H
#define SPURS_VENC_PROTO_H

#define VENC_CODEC_MPEG2	1
#define VENC_CODEC_H264		2

/*
 * Thread arguments, words of r3..r5:
 * r3 { codec, command queue, event queue, input memory EA }
 * r4 { slot size, slot count, output ring EA, output ring size }
 * r5 { debug flags (1: VENC_EVT_TRACE), 0, 0, 0 }
 * The input memory starts with the parameter area, the slots follow it.
 */
#define VENC_ARG_WORDS		12

/* parameter area */
#define VENC_PAR_MB_W		0x00	/* coded size in macroblocks (per field picture for H.264 fields) */
#define VENC_PAR_MB_H		0x04
#define VENC_PAR_FORMAT		0x08	/* VENC_FMT_* */
#define VENC_PAR_Y_PITCH	0x0c
#define VENC_PAR_C_PITCH	0x10
#define VENC_PAR_CB_OFF		0x14	/* NV12: the CbCr plane */
#define VENC_PAR_CR_OFF		0x18
#define VENC_PAR_STRUCT		0x1c	/* VENC_PROGRESSIVE, VENC_FIELDS, VENC_FRAME_IL */
#define VENC_PAR_FRAME_SI_SIZE	0x20	/* H.264 0x100, MPEG-2 0x380 */
#define VENC_PAR_INIT_SI	0x80	/* 0x300 bytes */
#define VENC_PAR_FRAME_SI	0x380	/* up to 0x380 bytes */
#define VENC_PAR_SIZE		0x700
#define VENC_INIT_SI_SIZE	0x300
#define VENC_FRAME_SI_MAX	0x380

#define VENC_FMT_I420		1
#define VENC_FMT_NV12		2

#define VENC_PROGRESSIVE	0
#define VENC_FIELDS		1	/* H.264 field pair: two field pictures */
#define VENC_FRAME_IL		2	/* MPEG-2 interlaced frame picture */

/* host -> SPU, 16 bytes */
#define VENC_CMD_PICTURE	1	/* [1] slot */
#define VENC_CMD_FLUSH		2	/* end of stream after the pictures sent */
#define VENC_CMD_CONSUMED	3	/* [1] output ring bytes consumed in total (mod 2^32) */
#define VENC_CMD_QUIT		4
#define VENC_CMD_SIZE		16

/* SPU -> host */
#define VENC_EVT_READY		1
#define VENC_EVT_TAKEN		2	/* [1] slot, [2] picture number */
#define VENC_EVT_PACKET		3	/* [1] picture number, [2] ring offset, [3] size, [4] offset 2, [5] size 2,
					   [6] ring bytes written in total, +0x20 the completion message */
#define VENC_EVT_END		4	/* everything up to the end of stream is out; [1] pictures, [2] queues polled (no op 0x4f) */
#define VENC_EVT_STATUS		5	/* [1] [2] encoder status message words 3, 4 */
#define VENC_EVT_VERSION	6	/* [1] [2] encoder firmware version */
#define VENC_EVT_ERROR		7	/* [1] program error, [2] SP3 result or detail; the program ends */
#define VENC_EVT_TRACE		8	/* [1] queue (0 messages, 1 errors, 2 sent command), +0x20 the message */
#define VENC_EVT_HDR		0x20
#define VENC_EVT_DATA		0x80	/* PACKET: the completion message, READY: the create reply */
#define VENC_EVT_SIZE		(VENC_EVT_HDR + VENC_EVT_DATA)

/* VENC_EVT_ERROR codes */
#define VENC_ERR_ARGS		1
#define VENC_ERR_CREATE		2
#define VENC_ERR_MAP		3
#define VENC_ERR_QUEUE		4
#define VENC_ERR_PROTOCOL	5
#define VENC_ERR_OUTPUT		6	/* a coded picture larger than the output ring */

/* slots, the output ring and its records: offsets and sizes in multiples of 128 */
#define VENC_ALIGN		128

#endif
