// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine decoder control program: drives the hardware MPEG-2 / H.264 / VC-1
 * decoder service for libspurs (protocol in spurs_vdec_proto.h, decoder
 * messages and frame layout in the spursengine docs, codecs.md).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <stddef.h>

#include "sp3.h"
#include "spurs_vdec_proto.h"

struct sp3_packet sp3_pkt;

#define SVC_DEC_MPEG2		2
#define SVC_DEC_H264		3
#define SVC_DEC_VC1		4

#define DEC_TRANSFER_NOTIFY	3
#define DEC_RELEASE		5
#define DEC_START		6
#define DEC_VERSION		0x0a

#define EV_STATUS		0x20000
#define EV_TRANSFER_REQUEST	0x30000
#define EV_DECODE_COMPLETE	0x50000
#define EV_END			0x60000
#define EV_VERSION		0x70000

#define STREAM_GAP		0x200	/* kept free before the decoder's read position */
#define MAX_HELD		2	/* decoded pictures the decoder lends at once */
#define MAX_SLOTS		32
#define TICKS_MS		16700	/* decrementer, measured */
#define CHUNK			4096
#define MAX_TILES		64	/* a 2048 byte wide surface: 64 tiles of 32 bytes */

enum { TAG_IN = 1, TAG_STREAM, TAG_TILES, TAG_ROW };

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
	uint32_t codec, cmd_q, evt_q, start_param;
	uint32_t in_ea, in_size, out_ea, slot_size, nslots, max_w, max_h;
} arg;

static struct {
	uint32_t handle, cmd_q, evt_q, ip, mess_id;
	uint32_t stream_ea, stream_size, frame_ea, side_ea;
} dec;

static struct {
	int poll;				/* op 0x4f refused: poll the queues */
	/* input */
	uint32_t host_wr, spu_rd, in_off;
	int host_eos, eos_sent;
	/* VC-1: ends of the access units written by the host */
	uint32_t unit_end[VDEC_MAX_UNITS], unit_r, unit_w;
	/* the decoder's outstanding write window */
	int req;
	uint32_t req_id[2], req_rd, req_wr;
	/* pictures */
	uint32_t held[MAX_HELD][11];
	unsigned int held_n, held_r;
	int end_pending;
	uint8_t slot_busy[MAX_SLOTS];
	int quit;
} st;

static uint8_t gbuf[CHUNK + 128] __attribute__((aligned(128)));
static uint8_t sbuf[CHUNK] __attribute__((aligned(128)));
static uint8_t tbuf[MAX_TILES * 1024] __attribute__((aligned(128)));
static uint8_t rbuf[2][2048] __attribute__((aligned(128)));
static uint8_t sibuf[VDEC_SIDEINFO_SIZE] __attribute__((aligned(128)));
static uint32_t msg[0x350 / 4] __attribute__((aligned(16)));
static uint32_t evt[VDEC_EVT_SIZE / 4] __attribute__((aligned(16)));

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
	memset(evt, 0, VDEC_EVT_HDR);
	host_event(VDEC_EVT_ERROR, code, rc, VDEC_EVT_HDR);
	st.quit = 1;
}

static uint32_t dec_cmd(uint32_t code, const uint32_t *w, unsigned int n)
{
	uint32_t m[9], i;

	m[0] = code;
	m[1] = dec.mess_id++;
	m[2] = dec.ip;
	for (i = 0; i < n; i++)
		m[3 + i] = w[i];
	return queue_send(dec.cmd_q, m, 4 * (3 + n));
}

/* one message from the decoder (src 0) or the host (src 1) */
static uint32_t wait_message(unsigned int *src, uint32_t *len)
{
	static const uint32_t poll_order[2] = { 0, 1 };
	uint32_t rc, i;

	/* decoder events only while fewer than MAX_HELD pictures are held, like the vendor (0x23968) */
	if (st.held_n >= MAX_HELD) {
		sp3_pkt.w[0] = arg.cmd_q;
		sp3_pkt.w[1] = sp3_pkt.w[2] = 0;
		sp3_pkt.w[3] = SP3_TIMEOUT_INFINITE;
		rc = sp3_call(SP3_OP_MQUEUE_WAIT, 0x10);
		*src = 1;
		*len = sp3_pkt.w[3];
		if (!rc && *len <= sizeof(msg))
			memcpy(msg, &sp3_pkt.w[4], *len);
		return rc;
	}

	if (!st.poll) {
		sp3_pkt.w[0] = 2;
		sp3_pkt.w[1] = SP3_TIMEOUT_INFINITE;
		sp3_pkt.w[2] = sp3_pkt.w[3] = 0;
		sp3_pkt.w[4] = dec.evt_q;
		sp3_pkt.w[5] = sp3_pkt.w[6] = sp3_pkt.w[7] = 0;
		sp3_pkt.w[8] = arg.cmd_q;
		sp3_pkt.w[9] = sp3_pkt.w[10] = sp3_pkt.w[11] = 0;
		rc = sp3_call(SP3_OP_WAIT_MULTIPLE, 0x30);
		if (rc == SP3_RC_INVALID_COMMAND || rc == SP3_RC_COMMAND_NOT_IMPLEMENTED) {
			st.poll = 1;
		} else {
			if (!rc)
				rc = sp3_pkt.w[1] & 0xff;
			*src = sp3_pkt.w[0];
			*len = sp3_pkt.w[3];
			if (!rc && *len <= sizeof(msg))
				memcpy(msg, &sp3_pkt.w[4], *len);
			return rc;
		}
	}

	/* the decoder polled, the host with a short blocking wait */
	for (;;) {
		for (i = 0; i < 2; i++) {
			sp3_pkt.w[0] = poll_order[i] ? arg.cmd_q : dec.evt_q;
			sp3_pkt.w[1] = sp3_pkt.w[2] = 0;
			sp3_pkt.w[3] = poll_order[i] ? 1 : 0;
			rc = sp3_call(SP3_OP_MQUEUE_WAIT, 0x10);
			if (rc == SP3_RC_TIMED_OUT)
				continue;
			*src = poll_order[i];
			*len = sp3_pkt.w[3];
			if (!rc && *len <= sizeof(msg))
				memcpy(msg, &sp3_pkt.w[4], *len);
			return rc;
		}
	}
}

/* stream writer: whole 16-byte blocks into the decoder's ring */
static uint32_t sw_off, sw_len;

static uint32_t sw_cap(void)
{
	uint32_t room = dec.stream_size - sw_off;

	return room < CHUNK ? room : CHUNK;
}

static void sw_flush(void)
{
	if (!sw_len)
		return;
	dma(sbuf, dec.stream_ea + sw_off, (sw_len + 15) & ~15u, TAG_STREAM, 1);
	dma_wait(TAG_STREAM);
	sw_off = (sw_off + sw_len) % dec.stream_size;
	sw_len = 0;
}

static void sw_put(const uint8_t *p, uint32_t n)
{
	while (n) {
		uint32_t k = sw_cap() - sw_len;

		if (k > n)
			k = n;
		memcpy(sbuf + sw_len, p, k);
		sw_len += k;
		p += k;
		n -= k;
		if (sw_len == sw_cap())
			sw_flush();
	}
}

/* copy n bytes of the input ring into the stream ring */
static void copy_input(uint32_t n)
{
	while (n) {
		uint32_t k = n < CHUNK ? n : CHUNK, a, end;

		if (k > arg.in_size - st.in_off)
			k = arg.in_size - st.in_off;
		a = st.in_off & ~15u;
		end = (st.in_off + k + 15) & ~15u;
		dma(gbuf, arg.in_ea + a, end - a, TAG_IN, 0);
		dma_wait(TAG_IN);
		sw_put(gbuf + (st.in_off - a), k);
		st.in_off = (st.in_off + k) % arg.in_size;
		n -= k;
	}
}

/* answer the decoder's transfer request with what the host has written */
static void feed(void)
{
	uint32_t avail = st.host_wr - st.spu_rd, free, space, n, w[2];
	const int vc1 = arg.codec == VDEC_CODEC_VC1;
	int eos;

	if (!st.req || st.eos_sent)
		return;
	free = st.req_rd > st.req_wr ? st.req_rd - st.req_wr : st.req_rd + dec.stream_size - st.req_wr;
	space = free > STREAM_GAP ? free - STREAM_GAP : 0;
	/* one access unit per commit: with several, the VC-1 decoder hangs before the end of the stream */
	if (vc1 && st.unit_r != st.unit_w)
		avail = st.unit_end[st.unit_r % VDEC_MAX_UNITS] - st.spu_rd;
	n = avail < space ? avail : space;
	eos = st.host_eos && n == avail && (!vc1 || !n);
	if (!n && !eos)
		return;

	sw_off = st.req_wr;
	sw_len = 0;
	copy_input(n);
	/* a commit ends 128-byte aligned: zeros after the last access unit */
	if (sw_len & (VDEC_ALIGN - 1)) {
		uint32_t pad = VDEC_ALIGN - (sw_len & (VDEC_ALIGN - 1));

		memset(sbuf + sw_len, 0, pad);
		sw_len += pad;
	}
	sw_flush();

	w[0] = eos ? 1u << 24 : 0;
	w[1] = sw_off;
	msg[0] = DEC_TRANSFER_NOTIFY;
	msg[1] = st.req_id[0];
	msg[2] = st.req_id[1];
	msg[3] = w[0];
	msg[4] = w[1];
	if (queue_send(dec.cmd_q, msg, 0x14))
		fail(VDEC_ERR_QUEUE, 0);
	st.req = 0;
	st.eos_sent = eos;
	st.spu_rd += n;
	if (vc1 && n && n == avail)
		st.unit_r++;
	if (n)
		host_event(VDEC_EVT_CONSUMED, st.spu_rd, 0, 16);
}

/* tiled frame memory: 1 KB tiles of 32 columns x 16 field lines x 2 fields */
static uint32_t tiles_r = 0xffffffff;

static void load_tiles(uint32_t r, uint32_t t0, uint32_t t1)
{
	uint32_t t = t0;

	while (t <= t1) {
		uint32_t te = (t | 7) < t1 ? (t | 7) : t1;
		uint32_t block = 256 * ((r >> 2) & 1023) + 32 * ((t >> 3) & 7) + 8 * (r & 3) + (t & 7);

		dma(tbuf + 1024 * (t - t0), dec.frame_ea + 1024 * block, 1024 * (te - t + 1), TAG_TILES, 0);
		t = te + 1;
	}
	dma_wait(TAG_TILES);
	tiles_r = r;
}

/*
 * One surface row (field line g, parity f) from column x0, w bytes: the 8-byte
 * pieces of the loaded tiles (unit 2c+f, line g & 15, units swapped in odd tile
 * rows) form a linear row of whole tiles, shifted to x0 on the way out.
 */
static vec_uchar16 lrow[2 * MAX_TILES + 2];

static void extract(uint8_t *dst, uint32_t x0, uint32_t w, uint32_t g, uint32_t f, uint32_t ntiles)
{
	static const vec_uchar16 pick[2][2] = {
		{ { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 },
		  { 0, 1, 2, 3, 4, 5, 6, 7, 24, 25, 26, 27, 28, 29, 30, 31 } },
		{ { 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23 },
		  { 8, 9, 10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29, 30, 31 } },
	};
	uint32_t line = (g & 15) * 8, swap = (g >> 4) & 1 ? 0x200 : 0, off[4], c, t, q, sh, nq;
	vec_uchar16 *out = (vec_uchar16 *)dst, rot;
	const vec_uchar16 pat = pick[(g & 1)][(g & 1)];
	const vec_ushort8 bytes = { 0x0001, 0x0203, 0x0405, 0x0607, 0x0809, 0x0a0b, 0x0c0d, 0x0e0f };

	for (c = 0; c < 4; c++)
		off[c] = (((2 * c + f) * 128 + line) ^ swap) & ~15u;
	for (t = 0; t < ntiles; t++) {
		const uint8_t *tb = tbuf + 1024 * t;

		lrow[2 * t] = spu_shuffle(*(const vec_uchar16 *)(tb + off[0]), *(const vec_uchar16 *)(tb + off[1]), pat);
		lrow[2 * t + 1] = spu_shuffle(*(const vec_uchar16 *)(tb + off[2]),
					      *(const vec_uchar16 *)(tb + off[3]), pat);
	}
	sh = x0 & 31;
	nq = (w + 15) >> 4;
	/* bytes 0..15 + sh: no byte add on the SPU, halfwords never carry here */
	rot = (vec_uchar16)spu_add(bytes, spu_splats((unsigned short)((sh & 15) * 0x0101)));
	for (q = 0; q < nq; q++)
		out[q] = spu_shuffle(lrow[q + (sh >> 4)], lrow[q + (sh >> 4) + 1], rot);
}

enum { ROWS_MPEG2, ROWS_H264_LUMA, ROWS_H264_CHROMA };

struct plane {
	int kind;
	uint32_t base;		/* MPEG-2: first frame row of the surface, H.264: G0 */
	uint32_t x0, width, rows, ea, pitch;
};

static void row_pos(const struct plane *p, uint32_t y, uint32_t *g, uint32_t *f)
{
	uint32_t l;

	switch (p->kind) {
	case ROWS_MPEG2:
		*g = (p->base + y) >> 1;
		*f = (p->base + y) & 1;
		break;
	case ROWS_H264_LUMA:
		l = y >> 1;
		*g = p->base + 3 * (l >> 1) + 2 * (l & 1);
		*f = y & 1;
		break;
	default:
		*g = p->base + 3 * (y >> 1) + 1;
		*f = y & 1;
		break;
	}
}

static void convert(const struct plane *p)
{
	uint32_t t0 = p->x0 >> 5, t1 = (p->x0 + p->width - 1) >> 5, y, g, f, size;
	unsigned int b = 0;

	if (!p->width || t1 - t0 >= MAX_TILES)
		return;
	size = (p->width + 15) & ~15u;
	tiles_r = 0xffffffff;
	for (y = 0; y < p->rows; y++) {
		row_pos(p, y, &g, &f);
		if (g >> 4 != tiles_r)
			load_tiles(g >> 4, t0, t1);
		dma_wait(TAG_ROW + b);
		extract(rbuf[b], p->x0, p->width, g, f, t1 - t0 + 1);
		dma(rbuf[b], p->ea + y * p->pitch, size, TAG_ROW + b, 1);
		b ^= 1;
	}
	dma_wait(TAG_ROW);
	dma_wait(TAG_ROW + 1);
}

static uint32_t si(unsigned int off)
{
	return *(const uint32_t *)(sibuf + off);
}

static uint32_t crop(unsigned int off)
{
	uint32_t v = si(off);

	return v == VDEC_SI_NONE ? 0 : v;
}

/*
 * VC-1 output pictures: a 32 column / 2 frame row border, then luma rows,
 * 4 rows, interleaved chroma rows of the same columns.
 */
struct vc1_pos {
	uint32_t m5, w, h;		/* position word, decoded size */
};

#define VC1_MARK	0x8df3a1771bc9e054ull
#define VC1_LATE	40		/* ms, more than measured (17) */

static uint32_t vc1_x0(const struct vc1_pos *p)
{
	return 32 + 4 * ((p->m5 >> 19) & 0x1ff);
}

static uint32_t vc1_row(const struct vc1_pos *p)
{
	return 2 * ((p->m5 >> 3) & 0xffff) + 2;
}

/* the last eight bytes of the last chroma row: written last, after the left half the right one */
static uint32_t vc1_last_ea(const struct vc1_pos *p)
{
	uint32_t x = vc1_x0(p) + ((p->w - 8) & ~7u), y = vc1_row(p) + p->h + 4 + p->h / 2 - 1, t = x >> 5, r = y >> 5;
	uint32_t in = (2 * ((x >> 3) & 3) + (y & 1)) * 128 + ((y >> 1) & 15) * 8;

	return dec.frame_ea + 1024 * (256 * ((r >> 2) & 1023) + 32 * ((t >> 3) & 7) + 8 * (r & 3) + (t & 7)) +
	       (r & 1 ? in ^ 0x200 : in);
}

static uint64_t mark[2] __attribute__((aligned(16)));
static struct vc1_pos marked[8];
static unsigned int nmarked;

static struct vc1_pos *vc1_find(uint32_t m5)
{
	unsigned int i;

	for (i = 0; i < nmarked; i++)
		if (marked[i].m5 == m5)
			return &marked[i];
	return NULL;
}

/*
 * DECODE_COMPLETE comes up to 17 ms before the decoder has written the whole
 * output picture. Each buffer is marked where it is written last before it goes
 * back; a buffer without a mark for this size gets the fixed time.
 */
static void vc1_wait_written(const struct vc1_pos *p)
{
	const struct vc1_pos *m = vc1_find(p->m5);
	uint32_t ea = vc1_last_ea(p), start = spu_readch(SPU_RdDec);

	if (!m || m->w != p->w || m->h != p->h) {
		delay(VC1_LATE * TICKS_MS);
		return;
	}
	do {
		mfc_get((uint8_t *)mark + (ea & 8), ea, 8, TAG_IN, 0, 0);
		dma_wait(TAG_IN);
	} while (mark[(ea & 8) >> 3] == VC1_MARK && start - spu_readch(SPU_RdDec) < VC1_LATE * TICKS_MS);
}

static void vc1_mark(const struct vc1_pos *p)
{
	struct vc1_pos *m = vc1_find(p->m5);
	uint32_t ea = vc1_last_ea(p);

	if (!p->w || !p->h)
		return;
	mark[0] = mark[1] = VC1_MARK;
	mfc_put((uint8_t *)mark + (ea & 8), ea, 8, TAG_IN, 0, 0);
	dma_wait(TAG_IN);
	if (!m)
		m = &marked[nmarked < 8 ? nmarked++ : 7];
	*m = *p;
}

/* convert the oldest lent picture into a free slot, give it back to the decoder */
static int output_picture(void)
{
	const uint32_t *m = st.held[st.held_r];
	uint32_t slot, w, h, pitch, uv, rel[6];
	struct plane p;
	struct vc1_pos pos = { 0 };

	for (slot = 0; slot < arg.nslots && st.slot_busy[slot]; slot++)
		;
	if (slot == arg.nslots)
		return 0;

	dma(sibuf, dec.side_ea + m[8], VDEC_SIDEINFO_SIZE, TAG_IN, 0);
	dma_wait(TAG_IN);
	w = si(VDEC_SI_WIDTH);
	h = si(VDEC_SI_HEIGHT);
	if (arg.codec == VDEC_CODEC_VC1) {
		pos.m5 = m[5];
		pos.w = w;
		pos.h = h;
		if (w && h)
			vc1_wait_written(&pos);
	}
	if (arg.codec != VDEC_CODEC_MPEG2) {
		uint32_t cl = crop(VDEC_SI_CROP_LEFT), cr = crop(VDEC_SI_CROP_RIGHT);
		uint32_t ct = crop(VDEC_SI_CROP_TOP), cb = crop(VDEC_SI_CROP_BOTTOM);

		w = cl + cr < w ? w - cl - cr : 0;
		h = ct + cb < h ? h - ct - cb : 0;
		p.x0 = 32 + 4 * ((m[5] >> 19) & 0x1ff) + ((cl & ~7u) >> 1) + (cl & 7);
		p.base = ((m[5] >> 3) + 3 * (ct >> 2) + 2) & 0xffff;
	}
	pitch = (w + VDEC_ALIGN - 1) & ~(VDEC_ALIGN - 1);
	uv = pitch * ((h + 1) & ~1u);
	if (!w || !h || w > 2048 || uv + pitch * ((h + 1) >> 1) > arg.slot_size) {
		w = h = 0;
		slot = 0xffffffff;
	}

	if (slot != 0xffffffff) {
		uint32_t ea = arg.out_ea + slot * arg.slot_size;

		if (arg.codec == VDEC_CODEC_H264) {
			p.kind = ROWS_H264_LUMA;
			p.width = w;
			p.rows = h;
			p.ea = ea;
			p.pitch = pitch;
			convert(&p);
			p.kind = ROWS_H264_CHROMA;
			p.x0 -= crop(VDEC_SI_CROP_LEFT) & 1;
			p.width = 2 * ((w + 1) >> 1);
			p.rows = (h + 1) >> 1;
			p.ea = ea + uv;
			convert(&p);
		} else {
			uint32_t cx, cbase;

			p.kind = ROWS_MPEG2;
			if (arg.codec == VDEC_CODEC_VC1) {
				p.x0 = vc1_x0(&pos) + crop(VDEC_SI_CROP_LEFT);
				p.base = vc1_row(&pos) + crop(VDEC_SI_CROP_TOP);
				cx = vc1_x0(&pos) + (crop(VDEC_SI_CROP_LEFT) & ~1u);
				cbase = vc1_row(&pos) + pos.h + 4 + crop(VDEC_SI_CROP_TOP) / 2;
			} else {
				p.x0 = (m[5] >> 18) & 0x7fc;
				p.base = 2 * ((m[5] >> 3) & 0xffff);
				cx = (m[6] >> 18) & 0x7fc;
				cbase = 2 * ((m[6] >> 3) & 0xffff);
			}
			p.width = w;
			p.rows = h;
			p.ea = ea;
			p.pitch = pitch;
			convert(&p);
			p.x0 = cx;
			p.base = cbase;
			p.width = 2 * ((w + 1) >> 1);
			p.rows = (h + 1) >> 1;
			p.ea = ea + uv;
			convert(&p);
		}
		st.slot_busy[slot] = 1;
	}

	rel[0] = m[3];
	rel[1] = m[5];
	rel[2] = m[6];
	rel[3] = m[7];
	rel[4] = m[8];
	rel[5] = m[10];
	if (arg.codec == VDEC_CODEC_VC1)
		vc1_mark(&pos);
	if (dec_cmd(DEC_RELEASE, rel, 6))
		fail(VDEC_ERR_QUEUE, 0);
	st.held_r ^= 1;
	st.held_n--;

	evt[3] = uv;
	evt[4] = w;
	evt[5] = h;
	evt[6] = evt[7] = 0;
	memcpy(evt + VDEC_EVT_HDR / 4, sibuf, VDEC_SIDEINFO_SIZE);
	host_event(VDEC_EVT_PICTURE, slot, pitch, VDEC_EVT_SIZE);
	return 1;
}

static void decoder_message(uint32_t len)
{
	switch (msg[0]) {
	case EV_TRANSFER_REQUEST:
		if (st.req || (msg[7] & (VDEC_ALIGN - 1)))
			fail(VDEC_ERR_PROTOCOL, msg[7]);
		st.req = 1;
		st.req_id[0] = msg[1];
		st.req_id[1] = msg[2];
		st.req_rd = msg[6] & ~(VDEC_ALIGN - 1);
		st.req_wr = msg[7];
		break;
	case EV_DECODE_COMPLETE:
		if (st.held_n == MAX_HELD || len < 44) {
			fail(VDEC_ERR_PROTOCOL, msg[0]);
			break;
		}
		memcpy(st.held[(st.held_r + st.held_n) % MAX_HELD], msg, 44);
		st.held_n++;
		break;
	case EV_END:
		st.end_pending = 1;
		break;
	case EV_STATUS:
		host_event(VDEC_EVT_STATUS, msg[3], msg[4], 16);
		if (msg[3] != 2)
			fail(VDEC_ERR_DECODER, msg[3]);
		break;
	case EV_VERSION:
		host_event(VDEC_EVT_VERSION, msg[3], msg[4], 16);
		break;
	default:			/* 0x10000, 0x40000, firmware log */
		break;
	}
}

static void decoder_start(void)
{
	const uint32_t w = arg.codec == VDEC_CODEC_H264 ? arg.start_param : 0;	/* VC-1 has no parameter */

	if (dec_cmd(DEC_START, &w, 1))
		fail(VDEC_ERR_QUEUE, 0);
}

static void host_message(void)
{
	switch (msg[0]) {
	case VDEC_CMD_DATA:
		if (arg.codec == VDEC_CODEC_VC1 && msg[1] != st.host_wr)
			st.unit_end[st.unit_w++ % VDEC_MAX_UNITS] = msg[1];
		st.host_wr = msg[1];
		st.host_eos = msg[2];
		break;
	case VDEC_CMD_RELEASE:
		if (msg[1] < arg.nslots)
			st.slot_busy[msg[1]] = 0;
		break;
	case VDEC_CMD_QUIT:
		st.quit = 1;
		break;
	}
}

static uint32_t map(uint32_t name, uint32_t size, uint32_t align, uint32_t *ea)
{
	uint32_t rc;

	sp3_pkt.w[0] = name;
	sp3_pkt.w[1] = 0;
	sp3_pkt.w[2] = size;
	sp3_pkt.w[3] = 0;
	sp3_pkt.w[4] = align;
	sp3_pkt.w[5] = 0;
	rc = sp3_call(SP3_OP_MEMORY_MAP, 0x18);
	*ea = sp3_pkt.w[0];
	return rc;
}

/* create the decoder service and map its buffers like Toshiba's programs */
static int decoder_init(void)
{
	/* the vendor programs create for 1920 x 1080; smaller maxima need less card memory */
	const uint32_t create[5] = { arg.max_w, arg.max_h == 1088 ? 1080 : arg.max_h, 0x200000, 0x2000, 0x100000 };
	uint32_t r[10], rc, ea, i;

	sp3_pkt.w[0] = arg.codec == VDEC_CODEC_H264 ? SVC_DEC_H264 :
		       arg.codec == VDEC_CODEC_VC1 ? SVC_DEC_VC1 : SVC_DEC_MPEG2;
	sp3_pkt.w[1] = sizeof(create);
	sp3_pkt.w[2] = sp3_pkt.w[3] = 0;
	memcpy(&sp3_pkt.w[4], create, sizeof(create));
	rc = sp3_call(SP3_OP_SERVICE_CREATE, 0x10 + sizeof(create));
	if (rc) {
		fail(VDEC_ERR_CREATE, rc);
		return -1;
	}
	dec.handle = sp3_pkt.w[0];
	for (i = 0; i < 10; i++)
		r[i] = sp3_pkt.w[4 + i];
	dec.cmd_q = r[0];
	dec.evt_q = r[1];
	dec.stream_size = r[6];
	dec.ip = arg.codec == VDEC_CODEC_MPEG2 ? 0 : 1;

	rc = map(r[2], r[6], 0, &dec.stream_ea);
	if (!rc && r[3] != 0xffffffff)
		rc = map(r[3], r[7], 0, &ea);
	if (!rc)
		rc = map(r[5], r[9], 0, &dec.side_ea);
	if (!rc)
		rc = map(r[4], r[8], 0x12, &dec.frame_ea);
	if (rc || !dec.stream_size || (dec.stream_size & (VDEC_ALIGN - 1))) {
		fail(VDEC_ERR_MAP, rc);
		return -1;
	}
	if (dec_cmd(DEC_VERSION, NULL, 0))
		return -1;
	decoder_start();
	return 0;
}

int main(vector unsigned int r3, vector unsigned int r4, vector unsigned int r5)
{
	unsigned int src;
	uint32_t len, rc;

	spu_writech(SPU_WrDec, 0xffffffff);	/* stopped until written, delay() needs it */
	memset(&st, 0, sizeof(st));
	memset(&dec, 0, sizeof(dec));
	arg.codec = spu_extract(r3, 0);
	arg.cmd_q = spu_extract(r3, 1);
	arg.evt_q = spu_extract(r3, 2);
	arg.start_param = spu_extract(r3, 3);
	arg.in_ea = spu_extract(r4, 0);
	arg.in_size = spu_extract(r4, 1);
	arg.out_ea = spu_extract(r4, 2);
	arg.slot_size = spu_extract(r4, 3);
	arg.max_w = spu_extract(r5, 1);
	arg.max_h = spu_extract(r5, 2);
	arg.nslots = spu_extract(r5, 0);

	if (arg.codec < VDEC_CODEC_MPEG2 || arg.codec > VDEC_CODEC_VC1 || !arg.in_size ||
	    (arg.in_size | arg.in_ea | arg.out_ea | arg.slot_size) & (VDEC_ALIGN - 1) ||
	    !arg.nslots || arg.nslots > MAX_SLOTS) {
		fail(VDEC_ERR_ARGS, 0);
		return 1;
	}
	if (decoder_init())
		return 1;
	memset(evt, 0, VDEC_EVT_HDR);
	host_event(VDEC_EVT_READY, 0, 0, 16);

	while (!st.quit) {
		rc = wait_message(&src, &len);
		if (rc) {
			fail(VDEC_ERR_QUEUE, rc);
			break;
		}
		if (src == 0)
			decoder_message(len);
		else
			host_message();

		feed();
		while (st.held_n && output_picture())
			;
		if (st.end_pending && !st.held_n) {
			/* everything is out: report and accept a new stream */
			host_event(VDEC_EVT_END, 0, 0, 16);
			st.end_pending = 0;
			st.eos_sent = 0;
			st.host_eos = 0;
			st.req = 0;
			decoder_start();
		}
	}

	sp3_pkt.w[0] = dec.handle;
	sp3_call(SP3_OP_SERVICE_DELETE, 4);
	return 0;
}
