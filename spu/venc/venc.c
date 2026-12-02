// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine encoder control program: drives the hardware MPEG-2 / H.264
 * encoder service for libspurs (protocol in spurs_venc_proto.h, encoder
 * messages and the input macroblock format in the spursengine docs,
 * codecs.md).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <stddef.h>

#include "sp3.h"
#include "spurs_venc_proto.h"

struct sp3_packet sp3_pkt;

#define SVC_ENC_MPEG2		5
#define SVC_ENC_H264		6

#define ENC_TRANSFER_NOTIFY	3
#define ENC_RELEASE		4
#define ENC_START		5
#define ENC_VERSION		9

#define EV_STATUS		0x20000
#define EV_TRANSFER_REQUEST	0x30000
#define EV_COMPLETION		0x50000
#define EV_END			0x60000
#define EV_VERSION		0x70000

#define FRAME_MEMS		8
#define STREAM_MEMS		2
#define MAX_REQ			6	/* transfer requests the vendor programs keep queued */
#define MAX_COMP		2	/* encode completions likewise */
#define MAX_SLOTS		32
#define STRIP			32	/* macroblocks per conversion strip */
#define COPY			16384

enum { TAG_PAR = 1, TAG_IN, TAG_OUT = TAG_IN + 2, TAG_COPY = TAG_OUT + 2 };
enum { IDLE, ENCODING, ENDING, ENDED };

void *memcpy(void *d, const void *s, size_t n)
{
	unsigned char *dp = d;
	const unsigned char *sp = s;

	while (n--)
		*dp++ = *sp++;
	return d;
}

void *memset(void *d, int c, size_t n)
{
	unsigned char *dp = d;

	while (n--)
		*dp++ = c;
	return d;
}

static struct {
	uint32_t codec, cmd_q, evt_q, in_ea;
	uint32_t slot_size, nslots, out_ea, out_size;
	uint32_t debug;
} arg;

static struct {
	uint32_t mb_w, mb_h, format, y_pitch, c_pitch, cb_off, cr_off, structure, fsi_size;
} par;

static struct {
	uint32_t handle, svc, cmd_q, msg_q, err_q, w16;
	uint32_t side_h, side_ea, init_off;
	uint32_t frame_h[FRAME_MEMS], frame_ea[FRAME_MEMS];
	uint32_t stream_h[STREAM_MEMS], stream_ea[STREAM_MEMS];
} enc;

static struct {
	int poll;			/* op 0x4f refused: poll the queues */
	int state, flush, quit;
	/* transfer requests: words 3..7 */
	uint32_t req[MAX_REQ][5];
	unsigned int req_n, req_r;
	/* completions */
	uint32_t comp[MAX_COMP][VENC_EVT_DATA / 4];
	unsigned int comp_n, comp_r;
	/* host pictures in order */
	uint32_t pic[MAX_SLOTS];
	unsigned int pic_n, pic_r;
	uint32_t pic_number;
	/* output ring: totals mod 2^32, write position */
	uint32_t out_written, out_consumed, out_pos;
} st;

static uint8_t parbuf[VENC_PAR_SIZE] __attribute__((aligned(128)));
static vec_uchar16 inb[2][(16 * 512 + 8 * 512) / 16];
static vec_uchar16 outb[2][STRIP * 512 / 16];
static uint32_t msg[0x200 / 4] __attribute__((aligned(16)));
static uint32_t evt[VENC_EVT_SIZE / 4] __attribute__((aligned(16)));

static void dma_wait(unsigned int tag)
{
	mfc_write_tag_mask(1 << tag);
	mfc_read_tag_status_all();
}

/* size: multiple of 16, any length */
static void dma(void *ls, uint32_t ea, uint32_t size, unsigned int tag, int put)
{
	uint8_t *p = ls;

	while (size) {
		uint32_t n = size > 16384 ? 16384 : size;

		if (put)
			mfc_put(p, ea, n, tag, 0, 0);
		else
			mfc_get(p, ea, n, tag, 0, 0);
		p += n;
		ea += n;
		size -= n;
	}
}

static void delay(uint32_t ticks)
{
	uint32_t start = spu_readch(SPU_RdDec);

	while (start - spu_readch(SPU_RdDec) < ticks)
		;
}

static uint32_t queue_send(uint32_t q, const void *data, uint32_t len)
{
	uint32_t rc;

	do {
		sp3_pkt.w[0] = q;
		sp3_pkt.w[1] = 0;
		sp3_pkt.w[2] = 0;
		sp3_pkt.w[3] = len;
		memcpy(&sp3_pkt.w[4], data, len);
		rc = sp3_call(SP3_OP_MQUEUE_SIGNAL, 0x10 + len);
		if (rc == 9)		/* full: the reader catches up */
			delay(1000);
	} while (rc == 9);
	return rc;
}

static void host_event(uint32_t code, uint32_t a1, uint32_t a2, uint32_t len)
{
	evt[0] = code;
	evt[1] = a1;
	evt[2] = a2;
	queue_send(arg.evt_q, evt, len);
}

static void fail(uint32_t code, uint32_t rc)
{
	memset(evt, 0, VENC_EVT_HDR);
	host_event(VENC_EVT_ERROR, code, rc, VENC_EVT_HDR);
	st.quit = 1;
}

/* debug: every encoder message and command to the host, own buffer */
static void trace(uint32_t q, const uint32_t *m, uint32_t len)
{
	static uint32_t t[VENC_EVT_SIZE / 4] __attribute__((aligned(16)));

	if (!(arg.debug & 1))
		return;
	memset(t, 0, VENC_EVT_SIZE);
	t[0] = VENC_EVT_TRACE;
	t[1] = q;
	t[3] = len;
	memcpy(t + VENC_EVT_HDR / 4, m, len < VENC_EVT_DATA ? len : VENC_EVT_DATA);
	queue_send(arg.evt_q, t, VENC_EVT_SIZE);
}

/* encoder commands start with { code, 1, service id } */
static void enc_cmd(uint32_t code, const uint32_t *w, unsigned int n)
{
	uint32_t m[8], i;

	m[0] = code;
	m[1] = 1;
	m[2] = enc.svc;
	for (i = 0; i < n; i++)
		m[3 + i] = w[i];
	trace(2, m, 4 * (3 + n));
	if (queue_send(enc.cmd_q, m, 4 * (3 + n)))
		fail(VENC_ERR_QUEUE, code);
}

static uint32_t receive(uint32_t q, uint32_t timeout, uint32_t *len)
{
	uint32_t rc;

	sp3_pkt.w[0] = q;
	sp3_pkt.w[1] = sp3_pkt.w[2] = 0;
	sp3_pkt.w[3] = timeout;
	rc = sp3_call(SP3_OP_MQUEUE_WAIT, 0x10);
	*len = sp3_pkt.w[3];
	if (!rc && *len <= sizeof(msg))
		memcpy(msg, &sp3_pkt.w[4], *len);
	return rc;
}

/* one message from the encoder (src 0), its error queue (1) or the host (2) */
static uint32_t wait_message(unsigned int *src, uint32_t *len)
{
	uint32_t q[3] = { enc.msg_q, enc.err_q, arg.cmd_q }, rc, i;
	/* encoder messages only while there is room, like the vendor (0xc2e8) */
	const unsigned int first = st.req_n < MAX_REQ && st.comp_n < MAX_COMP ? 0 : 1;

	if (!st.poll) {
		sp3_pkt.w[0] = 3 - first;
		sp3_pkt.w[1] = SP3_TIMEOUT_INFINITE;
		sp3_pkt.w[2] = sp3_pkt.w[3] = 0;
		for (i = first; i < 3; i++) {
			sp3_pkt.w[4 * (i - first) + 4] = q[i];
			sp3_pkt.w[4 * (i - first) + 5] = 0;
			sp3_pkt.w[4 * (i - first) + 6] = 0;
			sp3_pkt.w[4 * (i - first) + 7] = 0;
		}
		rc = sp3_call(SP3_OP_WAIT_MULTIPLE, 0x10 + 0x10 * (3 - first));
		if (rc == SP3_RC_INVALID_COMMAND || rc == SP3_RC_COMMAND_NOT_IMPLEMENTED) {
			st.poll = 1;
		} else {
			if (!rc)
				rc = sp3_pkt.w[1] & 0xff;
			*src = sp3_pkt.w[0] + first;
			*len = sp3_pkt.w[3];
			if (!rc && *len <= sizeof(msg))
				memcpy(msg, &sp3_pkt.w[4], *len);
			return rc;
		}
	}

	/* the encoder queues polled, the host with a short blocking wait */
	for (;;) {
		for (i = first; i < 3; i++) {
			rc = receive(q[i], i == 2 ? 1 : 0, len);
			if (rc == SP3_RC_TIMED_OUT)
				continue;
			*src = i;
			return rc;
		}
	}
}

/*
 * Input conversion: one strip of up to STRIP macroblocks of a macroblock row,
 * source rows in LS (luma 16 x 512 bytes, then I420 Cb / Cr 8 x 256 bytes each
 * or NV12 CbCr 8 x 512 bytes), into 0x200-byte macroblocks. Each output
 * quadword holds two 8-byte block lines.
 */
struct lut {
	uint8_t q, a, b, hi;	/* output quadword, source rows, right half */
};

static struct lut luma[16], chroma[4];	/* chroma: Cb quadword, Cr = +4 or +2 */
static unsigned int cr_step;

static void conv_init(void)
{
	unsigned int i;

	for (i = 0; i < 16; i++) {
		unsigned int bx = i & 1, pair = (i >> 1) & 3, half = i >> 3;

		if (par.structure == VENC_FRAME_IL) {
			/* MPEG-2 interlaced: per field half 8x4 blocks, field line r = 4 * (pair >> 1) + ... */
			unsigned int f = half, rb = pair >> 1, p = pair & 1, r = 4 * rb + 2 * p;

			luma[i].q = 12 * f + 2 * (2 * rb + bx) + p;
			luma[i].a = 2 * r + f;
			luma[i].b = 2 * (r + 1) + f;
		} else {
			luma[i].q = 8 * half + 4 * bx + pair;
			luma[i].a = 8 * half + 2 * pair;
			luma[i].b = luma[i].a + 1;
		}
		luma[i].hi = bx;
	}
	for (i = 0; i < 4; i++) {
		if (par.structure == VENC_FRAME_IL) {
			unsigned int f = i >> 1, p = i & 1;

			chroma[i].q = 12 * f + 8 + p;
			chroma[i].a = 2 * (2 * p) + f;
			chroma[i].b = 2 * (2 * p + 1) + f;
			cr_step = 2;
		} else {
			chroma[i].q = 16 + i;
			chroma[i].a = 2 * i;
			chroma[i].b = 2 * i + 1;
			cr_step = 4;
		}
	}
}

static void convert_strip(const vec_uchar16 *in, vec_uchar16 *out, unsigned int k)
{
	static const vec_uchar16 lo = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	static const vec_uchar16 hi = { 8, 9, 10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29, 30, 31 };
	static const vec_uchar16 even = { 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30 };
	static const vec_uchar16 odd = { 1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31 };
	const vec_uchar16 zero = spu_splats((unsigned char)0);
	const vec_uchar16 *y = in, *c = in + 16 * 32;
	unsigned int m, i;

	for (m = 0; m < k; m++) {
		vec_uchar16 *o = out + 32 * m;

		for (i = 0; i < 16; i++)
			o[luma[i].q] = spu_shuffle(y[32 * luma[i].a + m], y[32 * luma[i].b + m], luma[i].hi ? hi : lo);
		if (par.format == VENC_FMT_NV12) {
			for (i = 0; i < 4; i++) {
				vec_uchar16 a = c[32 * chroma[i].a + m], b = c[32 * chroma[i].b + m];

				o[chroma[i].q] = spu_shuffle(a, b, even);
				o[chroma[i].q + cr_step] = spu_shuffle(a, b, odd);
			}
		} else {
			const vec_uchar16 *cb = c + (m >> 1), *cr = cb + 8 * 16, pat = m & 1 ? hi : lo;

			for (i = 0; i < 4; i++) {
				o[chroma[i].q] = spu_shuffle(cb[16 * chroma[i].a], cb[16 * chroma[i].b], pat);
				o[chroma[i].q + cr_step] = spu_shuffle(cr[16 * chroma[i].a], cr[16 * chroma[i].b], pat);
			}
		}
		for (i = 24; i < 32; i++)
			o[i] = zero;
	}
}

/* source rows of strip x0 (macroblocks) of macroblock row mby; field: 0/1 picks every other row */
static void fetch_strip(vec_uchar16 *buf, uint32_t slot_ea, uint32_t mby, uint32_t x0, uint32_t k, int field,
			unsigned int tag)
{
	uint32_t step = field >= 0 ? 2 : 1, f = field >= 0 ? field : 0, r, ea;
	uint8_t *ls = (uint8_t *)buf;

	for (r = 0; r < 16; r++) {
		ea = slot_ea + (step * (16 * mby + r) + f) * par.y_pitch + 16 * x0;
		mfc_get(ls + 512 * r, ea, 16 * k, tag, 0, 0);
	}
	ls += 16 * 512;
	for (r = 0; r < 8; r++) {
		uint32_t row = step * (8 * mby + r) + f;

		if (par.format == VENC_FMT_NV12) {
			mfc_get(ls + 512 * r, slot_ea + par.cb_off + row * par.c_pitch + 16 * x0, 16 * k, tag, 0, 0);
		} else {
			uint32_t n = (8 * k + 15) & ~15u;

			mfc_get(ls + 256 * r, slot_ea + par.cb_off + row * par.c_pitch + 8 * x0, n, tag, 0, 0);
			mfc_get(ls + 2048 + 256 * r, slot_ea + par.cr_off + row * par.c_pitch + 8 * x0, n, tag, 0, 0);
		}
	}
}

/* one picture (or field) from a slot into frame memory, double-buffered */
static void convert_picture(uint32_t slot_ea, uint32_t dst, int field)
{
	const uint32_t strips = (par.mb_w + STRIP - 1) / STRIP, total = strips * par.mb_h;
	uint32_t i;

	fetch_strip(inb[0], slot_ea, 0, 0, par.mb_w < STRIP ? par.mb_w : STRIP, field, TAG_IN);
	for (i = 0; i < total; i++) {
		const unsigned int b = i & 1;
		uint32_t mby = i / strips, x0 = STRIP * (i % strips), k = par.mb_w - x0 < STRIP ? par.mb_w - x0 : STRIP;

		if (i + 1 < total) {
			uint32_t ny = (i + 1) / strips, nx = STRIP * ((i + 1) % strips);

			fetch_strip(inb[b ^ 1], slot_ea, ny, nx, par.mb_w - nx < STRIP ? par.mb_w - nx : STRIP, field,
				    TAG_IN + (b ^ 1));
		}
		dma_wait(TAG_IN + b);
		dma_wait(TAG_OUT + b);
		convert_strip(inb[b], outb[b], k);
		dma(outb[b], dst + 0x200 * (mby * par.mb_w + x0), 0x200 * k, TAG_OUT + b, 1);
	}
	dma_wait(TAG_OUT);
	dma_wait(TAG_OUT + 1);
}

static int frame_index(uint32_t h)
{
	int i;

	for (i = 0; i < FRAME_MEMS; i++)
		if (enc.frame_h[i] == h && h != 0xffffffff)
			return i;
	return -1;
}

static void notify(const uint32_t *r, uint32_t valid)
{
	const uint32_t w[5] = { valid, par.structure != VENC_PROGRESSIVE, r[0], r[3], r[4] };

	enc_cmd(ENC_TRANSFER_NOTIFY, w, 5);
}

/* the oldest host picture into the oldest transfer request */
static void write_picture(void)
{
	const uint32_t *r = st.req[st.req_r], slot = st.pic[st.pic_r];
	const uint32_t slot_ea = arg.in_ea + VENC_PAR_SIZE + slot * arg.slot_size;
	int fi = frame_index(r[0]);

	if (fi < 0) {
		fail(VENC_ERR_PROTOCOL, r[0]);
		return;
	}
	if (par.structure == VENC_FIELDS) {
		convert_picture(slot_ea, enc.frame_ea[fi] + r[1], 0);
		convert_picture(slot_ea, enc.frame_ea[fi] + r[2], 1);
	} else {
		convert_picture(slot_ea, enc.frame_ea[fi] + r[1], -1);
	}
	dma(parbuf + VENC_PAR_FRAME_SI, enc.side_ea + r[4], par.fsi_size, TAG_PAR, 1);
	dma_wait(TAG_PAR);
	notify(r, 1);

	st.req_r = (st.req_r + 1) % MAX_REQ;
	st.req_n--;
	st.pic_r = (st.pic_r + 1) % MAX_SLOTS;
	st.pic_n--;
	memset(evt, 0, VENC_EVT_HDR);
	host_event(VENC_EVT_TAKEN, slot, st.pic_number++, 16);
}

/* copy n bytes from card address src to the output ring at its write position (128-aligned) */
static void copy_out(uint32_t src, uint32_t n)
{
	uint32_t pos = st.out_pos, b = 0;

	while (n) {
		uint32_t k = n < COPY ? n : COPY;

		if (k > arg.out_size - pos)
			k = arg.out_size - pos;
		dma_wait(TAG_COPY + b);
		dma(outb[b], src, k, TAG_COPY + b, 0);
		dma_wait(TAG_COPY + b);
		dma(outb[b], arg.out_ea + pos, k, TAG_COPY + b, 1);
		src += k;
		n -= k;
		pos = (pos + k) % arg.out_size;
		b ^= 1;
	}
	dma_wait(TAG_COPY);
	dma_wait(TAG_COPY + 1);
}

/* ring space of a chunk: from the 16-byte block holding its start, records 128-aligned */
static uint32_t chunk_space(uint32_t ea, uint32_t size)
{
	return size ? ((ea & 15) + size + VENC_ALIGN - 1) & ~(VENC_ALIGN - 1) : 0;
}

static uint32_t chunk_read(uint32_t ea, uint32_t size)
{
	return ((ea & 15) + size + 15) & ~15u;
}

/* the oldest completion to the host, the stream buffer back to the encoder; 0 while the ring is full */
static int output_packet(void)
{
	const uint32_t *m = st.comp[st.comp_r];
	uint32_t ea1, ea2 = 0, n1, n2, s2, need, i, w[3];

	for (i = 0; i < STREAM_MEMS && enc.stream_h[i] != m[4]; i++)
		;
	/* word 15 = 4: no output picture, no stream buffer (handle 0) */
	if (m[15] != 4 && i == STREAM_MEMS) {
		fail(VENC_ERR_PROTOCOL, m[4]);
		return 0;
	}
	if (m[15] != 4) {
		ea1 = enc.stream_ea[i] + m[7];
		s2 = enc.svc == SVC_ENC_H264 && par.structure == VENC_FIELDS ? m[10] : 0;
		ea2 = enc.stream_ea[i] + m[8];
		n1 = chunk_space(ea1, m[9]);
		n2 = chunk_space(ea2, s2);
		need = n1 + n2;
		if (need > arg.out_size) {
			fail(VENC_ERR_OUTPUT, need);
			return 0;
		}
		if (need > arg.out_size - (st.out_written - st.out_consumed))
			return 0;

		memset(evt, 0, VENC_EVT_HDR);
		evt[1] = m[3];
		evt[2] = st.out_pos + (ea1 & 15);
		evt[3] = m[9];
		copy_out(ea1 & ~15u, chunk_read(ea1, m[9]));
		st.out_written += n1;
		st.out_pos = (st.out_pos + n1) % arg.out_size;
		if (s2) {
			evt[4] = st.out_pos + (ea2 & 15);
			evt[5] = s2;
			copy_out(ea2 & ~15u, chunk_read(ea2, s2));
			st.out_written += n2;
			st.out_pos = (st.out_pos + n2) % arg.out_size;
		}
		evt[6] = st.out_written;
	} else {
		memset(evt, 0, VENC_EVT_HDR);
		evt[1] = m[3];
		evt[6] = st.out_written;
	}
	memcpy(evt + VENC_EVT_HDR / 4, m, VENC_EVT_DATA);
	evt[0] = VENC_EVT_PACKET;
	queue_send(arg.evt_q, evt, VENC_EVT_SIZE);

	if (m[15] != 4) {
		w[0] = m[4];
		w[1] = 0;
		w[2] = enc.w16;
		enc_cmd(ENC_RELEASE, w, 3);
	}
	st.comp_r = (st.comp_r + 1) % MAX_COMP;
	st.comp_n--;
	return 1;
}

static void encoder_message(uint32_t len)
{
	switch (msg[0]) {
	case EV_TRANSFER_REQUEST:
		if (st.state == ENDING || st.state == ENDED)	/* after the end notify: nothing to give */
			break;
		if (st.req_n == MAX_REQ || len < 32) {
			fail(VENC_ERR_PROTOCOL, msg[0]);
			break;
		}
		memcpy(st.req[(st.req_r + st.req_n) % MAX_REQ], msg + 3, 20);
		st.req_n++;
		break;
	case EV_COMPLETION:
		if (st.comp_n == MAX_COMP || len < 64) {
			fail(VENC_ERR_PROTOCOL, msg[0]);
			break;
		}
		if (len < VENC_EVT_DATA)
			memset((uint8_t *)msg + len, 0, VENC_EVT_DATA - len);
		memcpy(st.comp[(st.comp_r + st.comp_n) % MAX_COMP], msg, VENC_EVT_DATA);
		st.comp_n++;
		break;
	case EV_END:
		if (st.state != ENDING)
			fail(VENC_ERR_PROTOCOL, msg[0]);
		st.state = ENDED;
		break;
	case EV_STATUS:
		host_event(VENC_EVT_STATUS, msg[3], msg[4], 16);
		break;
	case EV_VERSION:
		host_event(VENC_EVT_VERSION, msg[3], msg[4], 16);
		break;
	default:			/* 0x10000, 0x40000 */
		break;
	}
}

/* sequence start: parameters from the host, init side info to the encoder */
static void encoder_start(void)
{
	uint32_t w[4];

	dma(parbuf, arg.in_ea, VENC_PAR_SIZE, TAG_PAR, 0);
	dma_wait(TAG_PAR);
	par.mb_w = *(uint32_t *)(parbuf + VENC_PAR_MB_W);
	par.mb_h = *(uint32_t *)(parbuf + VENC_PAR_MB_H);
	par.format = *(uint32_t *)(parbuf + VENC_PAR_FORMAT);
	par.y_pitch = *(uint32_t *)(parbuf + VENC_PAR_Y_PITCH);
	par.c_pitch = *(uint32_t *)(parbuf + VENC_PAR_C_PITCH);
	par.cb_off = *(uint32_t *)(parbuf + VENC_PAR_CB_OFF);
	par.cr_off = *(uint32_t *)(parbuf + VENC_PAR_CR_OFF);
	par.structure = *(uint32_t *)(parbuf + VENC_PAR_STRUCT);
	par.fsi_size = *(uint32_t *)(parbuf + VENC_PAR_FRAME_SI_SIZE);
	if (!par.mb_w || par.mb_w > 120 || !par.mb_h || par.mb_h > 68 || (par.y_pitch | par.c_pitch) & 15 ||
	    (par.cb_off | par.cr_off) & 15 || par.fsi_size > VENC_FRAME_SI_MAX || par.fsi_size & 15 ||
	    (par.format != VENC_FMT_I420 && par.format != VENC_FMT_NV12) || par.structure > VENC_FRAME_IL) {
		fail(VENC_ERR_ARGS, 1);
		return;
	}
	conv_init();
	dma(parbuf + VENC_PAR_INIT_SI, enc.side_ea + enc.init_off, VENC_INIT_SI_SIZE, TAG_PAR, 1);
	dma_wait(TAG_PAR);
	w[0] = enc.side_h;
	w[1] = enc.init_off;
	w[2] = 0;
	w[3] = 0;
	enc_cmd(ENC_START, w, 4);
	st.pic_number = 0;
	st.state = ENCODING;
}

static void host_message(void)
{
	switch (msg[0]) {
	case VENC_CMD_PICTURE:
		if (msg[1] >= arg.nslots || st.pic_n == MAX_SLOTS) {
			fail(VENC_ERR_PROTOCOL, msg[1]);
			break;
		}
		st.pic[(st.pic_r + st.pic_n) % MAX_SLOTS] = msg[1];
		st.pic_n++;
		break;
	case VENC_CMD_FLUSH:
		st.flush = 1;
		break;
	case VENC_CMD_CONSUMED:
		st.out_consumed = msg[1];
		break;
	case VENC_CMD_QUIT:
		st.quit = 1;
		break;
	}
}

static void progress(void)
{
	/* a sequence starts with its first picture, also one sent while the last one ended */
	if (!st.quit && st.state == IDLE && st.pic_n)
		encoder_start();
	while (!st.quit && st.state == ENCODING && st.req_n && st.pic_n)
		write_picture();
	if (st.state == IDLE && st.flush) {
		st.flush = 0;
		host_event(VENC_EVT_END, 0, 0, 16);
	}
	if (!st.quit && st.state == ENCODING && st.flush && !st.pic_n && st.req_n) {
		/* end of stream: a notify without picture for the next request */
		notify(st.req[st.req_r], 0);
		st.req_r = (st.req_r + 1) % MAX_REQ;
		st.req_n--;
		st.state = ENDING;
	}
	while (!st.quit && st.comp_n && output_packet())
		;
	if (st.state == ENDED && !st.comp_n) {
		memset(evt, 0, VENC_EVT_HDR);
		host_event(VENC_EVT_END, st.pic_number, st.poll, 16);
		st.state = IDLE;
		st.flush = 0;
		st.req_n = st.req_r = 0;
	}
}

static uint32_t map(uint32_t name, uint32_t *ea)
{
	uint32_t rc;

	if (name == 0xffffffff) {
		*ea = 0;
		return 0;
	}
	/* the vendor maps the whole object, all arguments 0 */
	sp3_pkt.w[0] = name;
	sp3_pkt.w[1] = sp3_pkt.w[2] = sp3_pkt.w[3] = sp3_pkt.w[4] = sp3_pkt.w[5] = 0;
	rc = sp3_call(SP3_OP_MEMORY_MAP, 0x18);
	*ea = sp3_pkt.w[0];
	return rc;
}

static void unmap(uint32_t ea)
{
	if (!ea)
		return;
	sp3_pkt.w[0] = ea;
	sp3_pkt.w[1] = 0;
	sp3_call(SP3_OP_MEMORY_UNMAP, 8);
}

/* create the encoder service and map its memories like Toshiba's programs */
static int encoder_init(void)
{
	static const uint32_t create[7] = { 1920, 1088, 0x200000, 0, 0, 6, 6 };
	uint32_t r[17], rc, i;

	enc.svc = arg.codec == VENC_CODEC_H264 ? SVC_ENC_H264 : SVC_ENC_MPEG2;
	sp3_pkt.w[0] = enc.svc;
	sp3_pkt.w[1] = sizeof(create);
	sp3_pkt.w[2] = sp3_pkt.w[3] = 0;
	memcpy(&sp3_pkt.w[4], create, sizeof(create));
	rc = sp3_call(SP3_OP_SERVICE_CREATE, 0x10 + sizeof(create));
	if (rc) {
		fail(VENC_ERR_CREATE, rc);
		return -1;
	}
	enc.handle = sp3_pkt.w[0];
	for (i = 0; i < 17; i++)
		r[i] = sp3_pkt.w[4 + i];
	enc.cmd_q = r[0];
	enc.msg_q = r[1];
	enc.err_q = r[2];
	enc.side_h = r[3];
	enc.init_off = r[14];
	enc.w16 = r[16];
	rc = map(r[3], &enc.side_ea);
	for (i = 0; !rc && i < FRAME_MEMS; i++) {
		enc.frame_h[i] = r[4 + i];
		rc = map(r[4 + i], &enc.frame_ea[i]);
	}
	for (i = 0; !rc && i < STREAM_MEMS; i++) {
		enc.stream_h[i] = r[12 + i];
		rc = map(r[12 + i], &enc.stream_ea[i]);
	}
	if (rc || !enc.side_ea) {
		fail(VENC_ERR_MAP, rc);
		return -1;
	}
	/* the create reply for the host's notes */
	memset(evt, 0, VENC_EVT_SIZE);
	memcpy(evt + VENC_EVT_HDR / 4, r, sizeof(r));
	enc_cmd(ENC_VERSION, NULL, 0);
	return 0;
}

static void encoder_fini(void)
{
	unsigned int i;

	unmap(enc.side_ea);
	for (i = 0; i < FRAME_MEMS; i++)
		unmap(enc.frame_ea[i]);
	for (i = 0; i < STREAM_MEMS; i++)
		unmap(enc.stream_ea[i]);
	sp3_pkt.w[0] = enc.handle;
	sp3_call(SP3_OP_SERVICE_DELETE, 4);
}

int main(vector unsigned int r3, vector unsigned int r4, vector unsigned int r5)
{
	unsigned int src;
	uint32_t len, rc;

	memset(&st, 0, sizeof(st));
	memset(&enc, 0, sizeof(enc));
	arg.codec = spu_extract(r3, 0);
	arg.cmd_q = spu_extract(r3, 1);
	arg.evt_q = spu_extract(r3, 2);
	arg.in_ea = spu_extract(r3, 3);
	arg.slot_size = spu_extract(r4, 0);
	arg.nslots = spu_extract(r4, 1);
	arg.out_ea = spu_extract(r4, 2);
	arg.out_size = spu_extract(r4, 3);
	arg.debug = spu_extract(r5, 0);

	if ((arg.codec != VENC_CODEC_H264 && arg.codec != VENC_CODEC_MPEG2) || !arg.out_size || !arg.slot_size ||
	    (arg.in_ea | arg.slot_size | arg.out_ea | arg.out_size) & (VENC_ALIGN - 1) ||
	    !arg.nslots || arg.nslots > MAX_SLOTS) {
		fail(VENC_ERR_ARGS, 0);
		return 1;
	}
	if (encoder_init())
		return 1;
	/* READY carries the create reply words */
	evt[0] = VENC_EVT_READY;
	queue_send(arg.evt_q, evt, VENC_EVT_SIZE);

	while (!st.quit) {
		rc = wait_message(&src, &len);
		if (rc) {
			fail(VENC_ERR_QUEUE, rc);
			break;
		}
		if (src < 2) {
			trace(src, msg, len);
			encoder_message(len);
		} else
			host_message();
		progress();
	}

	encoder_fini();
	return 0;
}
