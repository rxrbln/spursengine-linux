// SPDX-License-Identifier: GPL-2.0
/*
 * libspurs video encoding: host side of the venc.elf protocol, the encoder
 * parameters (init side info, frame side info; spursengine docs codecs.md,
 * re-notes/codec_params.md).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "spurs_venc.h"
#include "spurs_venc_proto.h"

/* the SPU control program, linked in by venc_elf.S */
extern const uint8_t spurs_venc_elf[], spurs_venc_elf_end[];

#define READY_TIMEOUT	5000
#define SEND_RETRIES	10000	/* 1 ms apart */

struct pts_entry {
	uint32_t number;
	int64_t pts;
};

struct spurs_venc {
	struct spurs *s;
	struct spurs_venc_config cfg;
	struct spurs_program prog;
	uint32_t thread, cmd_q, evt_q;
	uint32_t in_mem, in_ea, in_size, slot_size, nslots, out_mem, out_ea, out_size;

	/* slot geometry */
	uint32_t coded_w, coded_h, mb_h, y_pitch, c_pitch, cb_off, cr_off;
	uint8_t par[VENC_PAR_SIZE];
	uint8_t *stage;

	pthread_t rx;
	int rx_started;
	pthread_mutex_t lock;
	pthread_cond_t cond;

	uint8_t *slot_busy;
	uint32_t sent;			/* pictures since the stream start */
	struct pts_entry *pts;		/* pictures not yet coded */
	unsigned int npts, pts_alloc;
	int64_t *in_order;		/* PTS in input order, for the DTS */
	unsigned int in_n, in_r, in_alloc;
	uint32_t coded;			/* packets since the stream start */
	int64_t first_pts, step;

	struct spurs_venc_packet *pkts;
	unsigned int npkts, pkts_alloc;
	int ready, ends, error, quit;
	unsigned int flushes, ends_rx;	/* a new stream starts when the last one is out */
	int in_stream;
	uint64_t version, last_status;
	unsigned int nstatus;
	uint32_t reply[17];
};

static int send_cmd(struct spurs_venc *e, uint32_t code, uint32_t a1)
{
	const struct timespec pause = { 0, 1000000 };
	uint8_t m[VENC_CMD_SIZE] = { 0 };
	unsigned int tries = 0;
	int ret;

	spurs_put_be32(m, code);
	spurs_put_be32(m + 4, a1);
	while ((ret = spurs_queue_send(e->s, e->cmd_q, m, sizeof(m))) == SP3_RC_OPERATION_FAILED &&
	       ++tries < SEND_RETRIES)
		nanosleep(&pause, NULL);
	return ret;
}

static void put(uint8_t *p, unsigned int off, uint32_t v)
{
	spurs_put_be32(p + off, v);
}

static uint32_t gcd(uint32_t a, uint32_t b)
{
	while (b) {
		uint32_t t = a % b;

		a = b;
		b = t;
	}
	return a;
}

/* frame rate: MPEG-2 frame_rate_code, H.264 rate field (codec_params.md 7) and VUI timing */
struct rate {
	uint32_t num, den, mpeg2, h264;
};

static const struct rate rates[] = {
	{ 24000, 1001, 1, 23 }, { 24, 1, 2, 24 }, { 25, 1, 3, 25 }, { 30000, 1001, 4, 29 }, { 30, 1, 5, 30 },
	{ 50, 1, 6, 50 }, { 60000, 1001, 7, 59 }, { 60, 1, 8, 60 }, { 15, 2, 0, 7 }, { 15000, 1001, 0, 14 },
	{ 25, 4, 0, 61 }, { 25, 2, 0, 62 }, { 12000, 1001, 0, 63 },
};

static int frame_rate(uint32_t num, uint32_t den, struct rate *r)
{
	uint32_t g = num && den ? gcd(num, den) : 1;
	unsigned int i;

	if (!num || !den)
		return -EINVAL;
	num /= g;
	den /= g;
	for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++)
		if (rates[i].num == num && rates[i].den == den) {
			*r = rates[i];
			return 0;
		}
	/* integer rates whose field values are not taken by the table */
	if (den == 1 && num <= 60 && num != 7 && num != 14 && num != 23 && num != 29 && num != 59) {
		r->num = num;
		r->den = 1;
		r->mpeg2 = 0;
		r->h264 = num;
		return 0;
	}
	return -EINVAL;
}

/* H.264 Table A-1: MaxFS, MaxMBPS, MaxBR (kbit/s), MaxCPB (kbit) */
static const struct {
	int idc;
	uint32_t fs, mbps, br, cpb;
} levels[] = {
	{ 11, 396, 3000, 192, 500 }, { 12, 396, 6000, 384, 1000 }, { 13, 396, 11880, 768, 2000 },
	{ 20, 396, 11880, 2000, 2000 }, { 21, 792, 19800, 4000, 4000 }, { 22, 1620, 20250, 4000, 4000 },
	{ 30, 1620, 40500, 10000, 10000 }, { 31, 3600, 108000, 14000, 14000 },
	{ 32, 5120, 216000, 20000, 20000 }, { 40, 8192, 245760, 20000, 25000 },
	{ 41, 8192, 245760, 50000, 62500 },
};

static const uint8_t h264_4x4_intra[16] = { 6, 13, 20, 28, 13, 20, 28, 32, 20, 28, 32, 37, 28, 32, 37, 42 };
static const uint8_t h264_4x4_inter[16] = { 10, 14, 20, 24, 14, 20, 24, 27, 20, 24, 27, 30, 24, 27, 30, 34 };
static const uint8_t mpeg2_intra[64] = {
	8, 16, 19, 22, 26, 27, 29, 34, 16, 16, 22, 24, 27, 29, 34, 37,
	19, 22, 26, 27, 29, 34, 34, 38, 22, 22, 26, 27, 29, 34, 37, 40,
	22, 26, 27, 29, 32, 35, 40, 48, 26, 27, 29, 32, 35, 40, 48, 58,
	26, 27, 29, 34, 38, 46, 56, 69, 27, 29, 35, 38, 46, 56, 69, 83,
};

/* H.264 Table 7-4 default 8x8 lists in raster order, from the anti-diagonal values */
static void h264_8x8(uint8_t *p, int inter)
{
	static const uint8_t intra_d[15] = { 6, 10, 13, 16, 18, 23, 25, 27, 29, 31, 33, 36, 38, 40, 42 };
	static const uint8_t inter_d[15] = { 9, 13, 15, 17, 19, 21, 22, 24, 25, 27, 28, 30, 32, 33, 35 };
	unsigned int x, y;

	for (y = 0; y < 8; y++)
		for (x = 0; x < 8; x++) {
			uint8_t v = inter ? inter_d[x + y] : intra_d[x + y];

			/* the (1,1) entries differ from the diagonal rule */
			if (x == 1 && y == 1)
				v = inter ? 13 : 11;
			p[8 * y + x] = v;
		}
}

/* colour description by the DVD / HD DVD rule: HD 1, SD at 25 / 50 fps 5, other SD 6 */
static uint32_t colour(const struct spurs_venc_config *c)
{
	if (c->height > 576)
		return 1;
	return c->fps_den == 1 && (c->fps_num == 25 || c->fps_num == 50) ? 5 : 6;
}

static int build_h264(struct spurs_venc *e, uint8_t *p, uint8_t *fsi, uint32_t fps_field, uint32_t avg,
		      uint32_t max)
{
	const struct spurs_venc_config *c = &e->cfg;
	const int il = c->interlaced, profile = c->profile ? c->profile : 100;
	const int cabac = profile != 66 && !c->cavlc;
	uint32_t mbs = (e->coded_w / 16) * (e->coded_h / 16), mbps, cpb, units, scale, i, crop_y;
	int level = c->level;

	if (profile != 66 && profile != 77 && profile != 100)
		return -EINVAL;
	if (profile == 66 && (c->bframes || il))
		return -EINVAL;
	mbps = (uint32_t)((uint64_t)mbs * c->fps_num / c->fps_den);
	for (i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
		if (level ? levels[i].idc != level :
			    mbs > levels[i].fs || mbps > levels[i].mbps || max > levels[i].br)
			continue;
		break;
	}
	if (i == sizeof(levels) / sizeof(levels[0]))
		return -EINVAL;
	level = levels[i].idc;
	cpb = levels[i].cpb * 1000 / 16384;
	if (cpb > 0x7ff)
		cpb = 0x7ff;
	if (c->fps_den == 1001) {
		units = 1001;
		scale = 2 * c->fps_num;
	} else {
		units = 1000;
		scale = 2000 * c->fps_num / c->fps_den;
	}

	put(p, 0x00, c->vbr);
	put(p, 0x04, il);
	put(p, 0x08, il && c->bottom_field_first);
	put(p, 0x0c, e->coded_w);
	put(p, 0x10, il);
	put(p, 0x18, e->coded_h);
	put(p, 0x1c, fps_field);
	put(p, 0x20, c->gop);
	put(p, 0x24, c->bframes);
	put(p, 0x28, c->idr_interval);
	put(p, 0x2c, 1);
	put(p, 0x30, 1);
	put(p, 0x34, c->gop);		/* SPS interval */
	put(p, 0x3c, 1);		/* access unit delimiter before the second field */
	put(p, 0x40, 1);		/* PPS interval */
	put(p, 0x44, cpb);
	put(p, 0x48, 0x21);
	put(p, 0x58, 90);
	put(p, 0x7c, profile);
	put(p, 0x80, level);
	crop_y = il ? 4 : 2;
	if (e->coded_w != c->width || e->coded_h != c->height) {
		put(p, 0x84, 1);
		put(p, 0x8c, (e->coded_w - c->width) / 2);
		put(p, 0x94, (e->coded_h - c->height) / crop_y);
	}
	put(p, 0x98, 1);
	/* P+0xac transform_8x8_mode_flag: the firmware writes 0 whatever it gets (measured) */
	put(p, 0xb8, cabac);
	put(p, 0xbc, il);		/* bottom_field_pic_order_in_frame_present_flag */
	/* VUI */
	put(p, 0xe8, 1);
	if (c->aspect == 2 || c->aspect == 3) {
		uint32_t sw = (c->aspect == 2 ? 4 : 16) * c->height, sh = (c->aspect == 2 ? 3 : 9) * c->width;
		uint32_t g = gcd(sw, sh);

		put(p, 0xec, 255);
		put(p, 0xf0, sw / g);
		put(p, 0xf4, sh / g);
	} else {
		put(p, 0xec, 1);
	}
	put(p, 0x100, 1);
	put(p, 0x104, 5);		/* video_format unspecified */
	put(p, 0x10c, 1);		/* colour description present (2 omits it, measured) */
	put(p, 0x110, colour(c));
	put(p, 0x114, colour(c));
	put(p, 0x118, colour(c));
	put(p, 0x128, 1);
	put(p, 0x12c, 1);
	put(p, 0x130, units);
	put(p, 0x134, scale);
	put(p, 0x138, 1);
	put(p, 0x144, 1);
	put(p, 0x148, 1);		/* bitstream restriction: the leading B pictures need the reorder depth */
	put(p, 0x14c, 1);
	put(p, 0x150, 2);
	put(p, 0x154, 1);
	put(p, 0x158, 16);
	put(p, 0x15c, 16);
	put(p, 0x160, c->bframes ? 1 : 0);
	put(p, 0x164, c->bframes ? 2 : 1);	/* = max_num_ref_frames the encoder writes */
	put(p, 0x168, 1);
	put(p, 0x16c, 1);		/* buffering period SEI */
	put(p, 0x170, 1);		/* picture timing SEI */
	put(p, 0x17c, 1);
	put(p, 0x1c0, 1);		/* access unit delimiters */
	put(p, 0x1cc, 25);
	for (i = 0; i < 3; i++) {
		memcpy(p + 0x1d0 + 16 * i, h264_4x4_intra, 16);
		memcpy(p + 0x200 + 16 * i, h264_4x4_inter, 16);
	}
	h264_8x8(p + 0x230, 0);
	h264_8x8(p + 0x270, 1);

	/* frame side info: rates in 1024 bit/s, template words, pic_struct */
	put(fsi, 0x00, (uint32_t)((uint64_t)avg * 1000 / 1024));
	put(fsi, 0x04, (uint32_t)((uint64_t)max * 1000 / 1024));
	put(fsi, 0x18, 5);
	put(fsi, 0x1c, 200);
	put(fsi, 0x3c, il ? (c->bottom_field_first ? 2 : 1) : 0);
	put(fsi, 0x90, 1);
	return 0x100;
}

static int build_mpeg2(struct spurs_venc *e, uint8_t *p, uint8_t *fsi, uint32_t frc, uint32_t avg, uint32_t max)
{
	const struct spurs_venc_config *c = &e->cfg;
	const int il = c->interlaced;
	int level = c->level;
	uint32_t vbv, i, fps1 = (c->fps_num + c->fps_den - 1) / c->fps_den;

	if (!frc || c->width % 16 || c->intra_dc_precision < 0 || c->intra_dc_precision > 2)
		return -EINVAL;
	if (!level) {
		if (c->width <= 720 && c->height <= 576 && fps1 <= 30 && max <= 15000)
			level = 8;
		else if (c->width <= 1440 && max <= 60000)
			level = 6;
		else
			level = 4;
	}
	switch (level) {
	case 8:
		vbv = 112;
		break;
	case 6:
		vbv = 448;
		break;
	case 4:
		vbv = 597;
		break;
	default:
		return -EINVAL;
	}

	put(p, 0x00, c->vbr);
	put(p, 0x04, c->aspect == 2 || c->aspect == 3 ? (uint32_t)c->aspect : 1);
	put(p, 0x08, c->width);
	put(p, 0x0c, frc);
	put(p, 0x10, c->height);
	put(p, 0x14, !il);		/* progressive_sequence */
	put(p, 0x18, c->intra_dc_precision);
	put(p, 0x2c, c->height != 480 && c->height != 576 && c->height != 1080);	/* as the vendor program */
	put(p, 0x30, !il);		/* progressive_frame */
	put(p, 0x34, c->closed_gop);
	put(p, 0x38, 1);		/* sequence header every GOP */
	put(p, 0x44, c->bframes);
	put(p, 0x48, c->gop);
	put(p, 0x4c, vbv);
	put(p, 0x50, 2);
	put(p, 0x54, 90);
	put(p, 0x58, colour(c));
	put(p, 0x5c, 1);		/* colour description present; the firmware takes 0 / 1 only */
	put(p, 0x60, 5);		/* video_format unspecified */
	put(p, 0x64, colour(c));
	put(p, 0x68, colour(c));
	put(p, 0x6c, c->width);
	put(p, 0x70, c->height);
	put(p, 0x74, 1);		/* sequence display extension present, 0 / 1 only */
	put(p, 0x94, 4);		/* Main profile */
	put(p, 0x98, level);
	put(p, 0xa8, 1);		/* time code marker bit */
	put(p, 0xb4, 7);
	for (i = 0; i < 64; i++) {
		put(p, 0xb8 + 4 * i, mpeg2_intra[i]);
		put(p, 0x1b8 + 4 * i, 16);
	}

	put(fsi, 0x00, avg);
	put(fsi, 0x04, max);
	put(fsi, 0x2c, il && !c->bottom_field_first);
	return VENC_FRAME_SI_MAX;
}

/* debug: SPURS_VENC_INIT_SI / SPURS_VENC_FRAME_SI = "offset=value,..." overrides side info words */
static void override(uint8_t *p, size_t size, const char *env)
{
	const char *s = getenv(env);

	while (s && *s) {
		char *end;
		unsigned long off = strtoul(s, &end, 0), v;

		if (*end != '=')
			break;
		v = strtoul(end + 1, &end, 0);
		if (off + 4 <= size && !(off & 3))
			put(p, off, v);
		s = *end == ',' ? end + 1 : end;
	}
}

static int build_params(struct spurs_venc *e)
{
	struct spurs_venc_config *c = &e->cfg;
	uint8_t *p = e->par + VENC_PAR_INIT_SI, *fsi = e->par + VENC_PAR_FRAME_SI;
	uint32_t pix_rate, avg, max;
	struct rate r;
	int fsi_size;

	if (frame_rate(c->fps_num, c->fps_den, &r))
		return -EINVAL;
	c->fps_num = r.num;
	c->fps_den = r.den;
	pix_rate = (uint32_t)((uint64_t)c->width * c->height * r.num / r.den);
	avg = c->bitrate ? c->bitrate : pix_rate / (c->codec == SPURS_VENC_H264 ? 8000 : 3000);
	if (avg < 100)
		avg = 100;
	max = c->vbr ? (c->max_bitrate ? c->max_bitrate : avg * 3 / 2) : avg;
	if (max < avg || max > 65000)
		return -EINVAL;

	memset(e->par, 0, sizeof(e->par));
	fsi_size = c->codec == SPURS_VENC_H264 ? build_h264(e, p, fsi, r.h264, avg, max) :
						 build_mpeg2(e, p, fsi, r.mpeg2, avg, max);
	if (fsi_size < 0)
		return fsi_size;
	override(p, VENC_INIT_SI_SIZE, "SPURS_VENC_INIT_SI");
	override(fsi, fsi_size, "SPURS_VENC_FRAME_SI");
	put(e->par, VENC_PAR_MB_W, e->coded_w / 16);
	put(e->par, VENC_PAR_MB_H, e->mb_h);
	put(e->par, VENC_PAR_FORMAT, c->format);
	put(e->par, VENC_PAR_Y_PITCH, e->y_pitch);
	put(e->par, VENC_PAR_C_PITCH, e->c_pitch);
	put(e->par, VENC_PAR_CB_OFF, e->cb_off);
	put(e->par, VENC_PAR_CR_OFF, e->cr_off);
	put(e->par, VENC_PAR_STRUCT, !c->interlaced ? VENC_PROGRESSIVE :
				     c->codec == SPURS_VENC_H264 ? VENC_FIELDS : VENC_FRAME_IL);
	put(e->par, VENC_PAR_FRAME_SI_SIZE, fsi_size);
	return 0;
}

static int check_config(struct spurs_venc *e)
{
	struct spurs_venc_config *c = &e->cfg;

	if (c->codec != SPURS_VENC_MPEG2 && c->codec != SPURS_VENC_H264)
		return -EINVAL;
	if (!c->format)
		c->format = SPURS_VENC_I420;
	if (c->format != SPURS_VENC_I420 && c->format != SPURS_VENC_NV12)
		return -EINVAL;
	if (c->width < 320 || c->width > 1920 || c->height < 240 || c->height > 1088 || (c->width | c->height) & 1)
		return -EINVAL;
	if (!c->gop)
		c->gop = 15;
	if (c->bframes > 2 || c->gop % (c->bframes + 1) || c->gop > (c->codec == SPURS_VENC_H264 ? 1023u : 18u))
		return -EINVAL;
	if (!c->idr_interval)
		c->idr_interval = c->gop;
	if (c->idr_interval % c->gop || c->idr_interval > 0x7fff)
		return -EINVAL;

	e->coded_w = (c->width + 15) & ~15u;
	/* H.264 fields: two field pictures of roundup16(height / 2) lines */
	if (c->interlaced && c->codec == SPURS_VENC_H264) {
		e->mb_h = (c->height / 2 + 15) / 16;
		e->coded_h = 32 * e->mb_h;
	} else {
		e->coded_h = (c->height + 15) & ~15u;
		e->mb_h = e->coded_h / 16;
	}
	e->y_pitch = e->coded_w;
	if (c->format == SPURS_VENC_NV12) {
		e->c_pitch = e->coded_w;
		e->cb_off = e->y_pitch * e->coded_h;
		e->cr_off = 0;
		e->slot_size = e->cb_off + e->c_pitch * e->coded_h / 2;
	} else {
		e->c_pitch = (e->coded_w / 2 + 15) & ~15u;
		e->cb_off = e->y_pitch * e->coded_h;
		e->cr_off = e->cb_off + e->c_pitch * e->coded_h / 2;
		e->slot_size = e->cr_off + e->c_pitch * e->coded_h / 2;
	}
	e->slot_size = (e->slot_size + VENC_ALIGN - 1) & ~(VENC_ALIGN - 1);
	return build_params(e);
}

/* H.264: slice type of the first slice, IDR; MPEG-2: picture_coding_type */
static uint32_t ue(const uint8_t *b, size_t n, size_t *bit)
{
	unsigned int z = 0, i;
	uint32_t v = 0;

	while (*bit < 8 * n && !(b[*bit / 8] >> (7 - *bit % 8) & 1) && z < 31) {
		z++;
		(*bit)++;
	}
	(*bit)++;
	for (i = 0; i < z; i++) {
		v = v << 1 | (*bit < 8 * n ? b[*bit / 8] >> (7 - *bit % 8) & 1 : 0);
		(*bit)++;
	}
	return (1u << z) - 1 + v;
}

static void classify(struct spurs_venc *e, struct spurs_venc_packet *p)
{
	const uint8_t *d = p->data;
	size_t i;

	for (i = 0; i + 4 < p->size; i++) {
		if (d[i] || d[i + 1] || d[i + 2] != 1)
			continue;
		if (e->cfg.codec == SPURS_VENC_MPEG2) {
			if (d[i + 3] == 0 && i + 5 < p->size) {
				static const char t[8] = { 0, 'I', 'P', 'B', 0, 0, 0, 0 };

				p->type = t[(d[i + 5] >> 3) & 7];
				p->keyframe = p->type == 'I';
				return;
			}
		} else {
			unsigned int nal = d[i + 3] & 31;

			if (nal == 1 || nal == 5) {
				static const char t[5] = { 'P', 'B', 'I', 'P', 'I' };
				size_t bit = 0;
				uint32_t st;

				ue(d + i + 4, p->size - i - 4, &bit);	/* first_mb_in_slice */
				st = ue(d + i + 4, p->size - i - 4, &bit);
				p->type = t[st % 5];
				p->keyframe = nal == 5;
				return;
			}
		}
	}
}

/* lock held: the PTS remembered for a picture number, forgotten */
static int64_t take_pts(struct spurs_venc *e, uint32_t number)
{
	unsigned int i;
	int64_t pts;

	for (i = 0; i < e->npts && e->pts[i].number != number; i++)
		;
	if (i == e->npts)
		return 0;
	pts = e->pts[i].pts;
	e->pts[i] = e->pts[--e->npts];
	return pts;
}

/* lock held: the PTS of a coded picture, and its DTS from the input order */
static void timestamps(struct spurs_venc *e, struct spurs_venc_packet *p)
{
	const unsigned int delay = e->cfg.bframes ? 1 : 0;

	p->pts = take_pts(e, p->number);
	if (e->coded < delay) {
		p->dts = e->first_pts - (delay - e->coded) * e->step;
	} else if (e->in_n) {
		p->dts = e->in_order[e->in_r];
		e->in_r = (e->in_r + 1) % e->in_alloc;
		e->in_n--;
	} else {
		p->dts = p->pts;
	}
	e->coded++;
}

/* a record of the output ring: from its 128-byte block, possibly wrapping */
static int ring_read(struct spurs_venc *e, uint32_t off, uint32_t size, uint8_t *dst, uint8_t **bounce,
		     size_t *bsize)
{
	uint32_t block = off & ~(VENC_ALIGN - 1), head = off - block;
	size_t total = (head + size + VENC_ALIGN - 1) & ~(size_t)(VENC_ALIGN - 1), first = e->out_size - block;
	int ret;

	if (total > *bsize) {
		uint8_t *b = realloc(*bounce, total);

		if (!b)
			return -ENOMEM;
		*bounce = b;
		*bsize = total;
	}
	if (first > total)
		first = total;
	ret = spurs_read(e->s, e->out_mem, block, *bounce, first);
	if (!ret && total > first)
		ret = spurs_read(e->s, e->out_mem, 0, *bounce + first, total - first);
	if (!ret)
		memcpy(dst, *bounce + head, size);
	return ret > 0 ? -EIO : ret;
}

static void packet_event(struct spurs_venc *e, const uint8_t *m, uint8_t **bounce, size_t *bsize)
{
	struct spurs_venc_packet p;
	uint32_t s1 = spurs_be32(m + 12), s2 = spurs_be32(m + 20), i;
	int ret = 0;

	memset(&p, 0, sizeof(p));
	p.number = spurs_be32(m + 4);
	for (i = 0; i < 32; i++)
		p.completion[i] = spurs_be32(m + VENC_EVT_HDR + 4 * i);
	p.size = (size_t)s1 + s2;
	if (p.size) {
		p.data = malloc(p.size);
		if (!p.data)
			ret = -ENOMEM;
		if (!ret)
			ret = ring_read(e, spurs_be32(m + 8), s1, p.data, bounce, bsize);
		if (!ret && s2)
			ret = ring_read(e, spurs_be32(m + 16), s2, p.data + s1, bounce, bsize);
	}
	if (!ret)
		ret = send_cmd(e, VENC_CMD_CONSUMED, spurs_be32(m + 24));
	if (!ret)
		classify(e, &p);

	pthread_mutex_lock(&e->lock);
	if (ret) {
		free(p.data);
		e->error = ret > 0 ? -EIO : ret;
	} else if (p.completion[15] == 4) {
		free(p.data);		/* "no output picture" */
		take_pts(e, p.number);
	} else {
		if (e->npkts == e->pkts_alloc) {
			unsigned int n = e->pkts_alloc ? 2 * e->pkts_alloc : 16;
			void *np = realloc(e->pkts, n * sizeof(*e->pkts));

			if (!np) {
				free(p.data);
				e->error = -ENOMEM;
				pthread_mutex_unlock(&e->lock);
				return;
			}
			e->pkts = np;
			e->pkts_alloc = n;
		}
		timestamps(e, &p);
		e->pkts[e->npkts++] = p;
	}
	pthread_mutex_unlock(&e->lock);
}

/* receiver: everything the SPU program reports */
static void *rx_thread(void *arg)
{
	struct spurs_venc *e = arg;
	uint8_t m[VENC_EVT_SIZE], *bounce = NULL;
	size_t bsize = 0;
	unsigned int i;

	for (;;) {
		uint32_t len = sizeof(m);
		int ret = spurs_queue_recv(e->s, e->evt_q, SP3_TIMEOUT_INFINITE, m, &len);

		if (!ret && len >= VENC_EVT_SIZE && spurs_be32(m) == VENC_EVT_PACKET) {
			packet_event(e, m, &bounce, &bsize);
			pthread_mutex_lock(&e->lock);
			pthread_cond_broadcast(&e->cond);
			pthread_mutex_unlock(&e->lock);
			continue;
		}
		pthread_mutex_lock(&e->lock);
		if (e->quit) {
			pthread_mutex_unlock(&e->lock);
			break;
		}
		if (ret || len < 16) {
			e->error = ret < 0 ? ret : -EIO;
			pthread_cond_broadcast(&e->cond);
			pthread_mutex_unlock(&e->lock);
			break;
		}
		switch (spurs_be32(m)) {
		case VENC_EVT_READY:
			e->ready = 1;
			if (len >= VENC_EVT_SIZE)
				for (i = 0; i < 17; i++)
					e->reply[i] = spurs_be32(m + VENC_EVT_HDR + 4 * i);
			break;
		case VENC_EVT_TAKEN:
			if (spurs_be32(m + 4) < e->nslots)
				e->slot_busy[spurs_be32(m + 4)] = 0;
			break;
		case VENC_EVT_END:
			e->ends++;
			e->ends_rx++;
			if (getenv("SPURS_VENC_DEBUG"))
				fprintf(stderr, "libspurs: encoder end after %u pictures%s\n", spurs_be32(m + 4),
					spurs_be32(m + 8) ? ", queues polled" : "");
			break;
		case VENC_EVT_STATUS:
			e->nstatus++;
			e->last_status = (uint64_t)spurs_be32(m + 4) << 32 | spurs_be32(m + 8);
			fprintf(stderr, "libspurs: encoder status %#x %#x\n", spurs_be32(m + 4), spurs_be32(m + 8));
			if (spurs_be32(m + 4) != 2)	/* 2: warning, as the decoders */
				e->error = -EIO;
			break;
		case VENC_EVT_TRACE:
			if (len >= VENC_EVT_SIZE) {
				static const char *const q[3] = { "message", "error", "command" };
				uint32_t n = spurs_be32(m + 12) / 4;

				fprintf(stderr, "libspurs: encoder %s", q[spurs_be32(m + 4) % 3]);
				for (i = 0; i < n && i < VENC_EVT_DATA / 4; i++)
					fprintf(stderr, " %x", spurs_be32(m + VENC_EVT_HDR + 4 * i));
				fprintf(stderr, "\n");
			}
			break;
		case VENC_EVT_VERSION:
			e->version = (uint64_t)spurs_be32(m + 4) << 32 | spurs_be32(m + 8);
			break;
		case VENC_EVT_ERROR:
			fprintf(stderr, "libspurs: encoder program error %u (%#x)\n", spurs_be32(m + 4),
				spurs_be32(m + 8));
			e->error = -EIO;
			break;
		}
		pthread_cond_broadcast(&e->cond);
		pthread_mutex_unlock(&e->lock);
	}
	free(bounce);
	return NULL;
}

static void deadline(struct timespec *ts, int timeout_ms)
{
	clock_gettime(CLOCK_MONOTONIC, ts);
	ts->tv_sec += timeout_ms / 1000;
	ts->tv_nsec += (long)(timeout_ms % 1000) * 1000000;
	if (ts->tv_nsec >= 1000000000) {
		ts->tv_sec++;
		ts->tv_nsec -= 1000000000;
	}
}

/* lock held; 0 when woken, -ETIMEDOUT */
static int wait_cond(struct spurs_venc *e, const struct timespec *ts)
{
	if (!ts)
		return pthread_cond_wait(&e->cond, &e->lock) ? -EIO : 0;
	return pthread_cond_timedwait(&e->cond, &e->lock, ts) == ETIMEDOUT ? -ETIMEDOUT : 0;
}

static void release_objects(struct spurs_venc *e)
{
	if (e->out_ea)
		spurs_mem_unmap(e->s, e->out_ea);
	if (e->out_mem)
		spurs_object_delete(e->s, e->out_mem);
	if (e->in_ea)
		spurs_mem_unmap(e->s, e->in_ea);
	if (e->in_mem)
		spurs_object_delete(e->s, e->in_mem);
	if (e->cmd_q)
		spurs_object_delete(e->s, e->cmd_q);
	if (e->evt_q)
		spurs_object_delete(e->s, e->evt_q);
	if (e->prog.mem)
		spurs_program_unload(e->s, &e->prog);
}

static void venc_free(struct spurs_venc *e)
{
	unsigned int i;

	pthread_mutex_destroy(&e->lock);
	pthread_cond_destroy(&e->cond);
	for (i = 0; i < e->npkts; i++)
		free(e->pkts[i].data);
	free(e->pkts);
	free(e->pts);
	free(e->in_order);
	free(e->slot_busy);
	free(e->stage);
	free(e);
}

static int create_objects(struct spurs_venc *e)
{
	struct spurs *s = e->s;
	int ret;

	ret = spurs_queue_create(s, SP3_HOST(SP3_W | SP3_X) | SP3_SPE(SP3_R), 16, VENC_CMD_SIZE, &e->cmd_q);
	if (!ret)	/* the host also writes it, to wake its receiver */
		ret = spurs_queue_create(s, SP3_HOST(SP3_R | SP3_W | SP3_X) | SP3_SPE(SP3_W), 16,
					 VENC_EVT_SIZE, &e->evt_q);
	if (!ret)
		ret = spurs_mem_create(s, SP3_HOST(SP3_W | SP3_X) | SP3_SPE_MAPPED(SP3_R), e->in_size, 0,
				       &e->in_mem);
	if (!ret)
		ret = spurs_mem_map(s, e->in_mem, 0, e->in_size, SP3_MAP_READ, &e->in_ea);
	if (!ret)
		ret = spurs_mem_create(s, SP3_HOST(SP3_R | SP3_X) | SP3_SPE_MAPPED(SP3_R | SP3_W), e->out_size, 0,
				       &e->out_mem);
	if (!ret)
		ret = spurs_mem_map(s, e->out_mem, 0, e->out_size, SP3_MAP_READ | SP3_MAP_WRITE, &e->out_ea);
	if (!ret)
		ret = spurs_program_load(s, spurs_venc_elf, spurs_venc_elf_end - spurs_venc_elf, &e->prog);
	if (!ret)
		ret = spurs_write(s, e->in_mem, 0, e->par, VENC_PAR_SIZE);
	return ret;
}

int spurs_venc_open(struct spurs *s, const struct spurs_venc_config *cfg, struct spurs_venc **out)
{
	struct spurs_venc *e;
	struct timespec ts;
	uint32_t args[VENC_ARG_WORDS] = { 0 };
	int ret;

	e = calloc(1, sizeof(*e));
	if (!e)
		return -ENOMEM;
	e->s = s;
	e->cfg = *cfg;
	pthread_mutex_init(&e->lock, NULL);
	{
		pthread_condattr_t ca;

		pthread_condattr_init(&ca);
		pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
		pthread_cond_init(&e->cond, &ca);
		pthread_condattr_destroy(&ca);
	}
	ret = check_config(e);
	e->nslots = cfg->slots ? cfg->slots : 3;
	e->out_size = cfg->output_size ? (cfg->output_size + VENC_ALIGN - 1) & ~(VENC_ALIGN - 1) : 4 << 20;
	e->in_size = VENC_PAR_SIZE + e->nslots * e->slot_size;
	/* a coded picture fills at most one 2 MiB stream buffer (create request word 2) */
	if (!ret && (e->nslots > 32 || e->out_size < 2 << 20))
		ret = -EINVAL;
	if (!ret && (!(e->slot_busy = calloc(e->nslots, 1)) || !(e->stage = malloc(e->slot_size))))
		ret = -ENOMEM;
	if (ret) {
		venc_free(e);
		return ret;
	}

	ret = spurs_connect_once(s);
	if (!ret) {
		ret = spurs_reserve(s, 0, 1000, 1,
				    cfg->codec == SPURS_VENC_H264 ? SP3_RESOURCE_ENCH : SP3_RESOURCE_ENCM);
		if (ret == 5)		/* this session holds a reservation already */
			ret = 0;
	}
	if (ret) {
		venc_free(e);
		return ret;
	}
	ret = create_objects(e);
	if (ret)
		goto err;
	ret = pthread_create(&e->rx, NULL, rx_thread, e) ? -EAGAIN : 0;
	if (ret)
		goto err;
	e->rx_started = 1;

	args[0] = cfg->codec == SPURS_VENC_H264 ? VENC_CODEC_H264 : VENC_CODEC_MPEG2;
	args[1] = e->cmd_q;
	args[2] = e->evt_q;
	args[3] = e->in_ea;
	args[4] = e->slot_size;
	args[5] = e->nslots;
	args[6] = e->out_ea;
	args[7] = e->out_size;
	args[8] = getenv("SPURS_VENC_DEBUG") ? 1 : 0;
	ret = spurs_program_run(s, &e->prog, args, VENC_ARG_WORDS, &e->thread);
	if (ret)
		goto err;

	deadline(&ts, READY_TIMEOUT);
	pthread_mutex_lock(&e->lock);
	while (!e->ready && !e->error && !ret)
		ret = wait_cond(e, &ts);
	if (!ret)
		ret = e->error;
	pthread_mutex_unlock(&e->lock);
	if (ret)
		goto err;
	*out = e;
	return 0;

err:
	spurs_venc_close(e);
	return ret;
}

void spurs_venc_close(struct spurs_venc *e)
{
	struct spurs_stop stop;

	if (!e)
		return;
	if (e->thread) {
		if (send_cmd(e, VENC_CMD_QUIT, 0) || spurs_thread_wait(e->s, e->thread, &stop))
			fprintf(stderr, "libspurs: encoder program did not stop\n");
		spurs_thread_delete(e->s, e->thread);
	}
	if (e->rx_started) {
		uint8_t wake[16] = { 0 };

		pthread_mutex_lock(&e->lock);
		e->quit = 1;
		pthread_mutex_unlock(&e->lock);
		spurs_queue_send(e->s, e->evt_q, wake, sizeof(wake));
		pthread_join(e->rx, NULL);
	}
	release_objects(e);
	venc_free(e);
}

/* a plane into the stage at the coded size, edges replicated */
static void stage_plane(uint8_t *dst, size_t dpitch, uint32_t dw, uint32_t dh, const uint8_t *src, size_t spitch,
			uint32_t w, uint32_t h, unsigned int bpp)
{
	uint32_t y, x;

	for (y = 0; y < dh; y++) {
		uint8_t *d = dst + y * dpitch;

		memcpy(d, src + (y < h ? y : h - 1) * spitch, (size_t)w * bpp);
		for (x = w; x < dw; x++)
			memcpy(d + (size_t)x * bpp, d + (size_t)(w - 1) * bpp, bpp);
	}
}

static int grow(void **p, unsigned int *alloc, unsigned int need, size_t size)
{
	unsigned int n;
	void *np;

	if (need <= *alloc)
		return 0;
	n = *alloc ? 2 * *alloc : 16;
	while (n < need)
		n *= 2;
	np = realloc(*p, n * size);
	if (!np)
		return -ENOMEM;
	*p = np;
	*alloc = n;
	return 0;
}

/* lock held: remember the PTS for the coded picture and the DTS order */
static int note_pts(struct spurs_venc *e, int64_t pts)
{
	if (grow((void **)&e->pts, &e->pts_alloc, e->npts + 1, sizeof(*e->pts)))
		return -ENOMEM;
	if (e->in_n == e->in_alloc) {
		unsigned int old = e->in_alloc, i;
		int64_t *n = malloc((old ? 2 * old : 16) * sizeof(*n));

		if (!n)
			return -ENOMEM;
		for (i = 0; i < e->in_n; i++)
			n[i] = e->in_order[(e->in_r + i) % old];
		free(e->in_order);
		e->in_order = n;
		e->in_alloc = old ? 2 * old : 16;
		e->in_r = 0;
	}
	if (!e->sent)
		e->first_pts = pts;
	else if (e->sent == 1)
		e->step = pts - e->first_pts;
	e->pts[e->npts].number = e->sent;
	e->pts[e->npts++].pts = pts;
	e->in_order[(e->in_r + e->in_n++) % e->in_alloc] = pts;
	return 0;
}

int spurs_venc_encode(struct spurs_venc *e, const struct spurs_venc_frame *f)
{
	const struct spurs_venc_config *c = &e->cfg;
	uint32_t slot;
	int ret = 0;

	pthread_mutex_lock(&e->lock);
	for (;;) {
		for (slot = 0; slot < e->nslots && e->slot_busy[slot]; slot++)
			;
		/* after a flush, the next stream waits until the last one is out */
		if ((slot < e->nslots && e->ends_rx == e->flushes) || e->error)
			break;
		ret = wait_cond(e, NULL);
		if (ret)
			break;
	}
	if (!ret)
		ret = e->error;
	if (!ret)
		e->slot_busy[slot] = 1;
	if (!ret && !e->in_stream) {
		/* the encoder numbers the pictures of each stream from 0 */
		e->in_stream = 1;
		e->sent = 0;
		e->coded = 0;
		e->npts = 0;
		e->in_n = 0;
	}
	pthread_mutex_unlock(&e->lock);
	if (ret)
		return ret;

	stage_plane(e->stage, e->y_pitch, e->coded_w, e->coded_h, f->data[0], f->pitch[0], c->width, c->height, 1);
	if (c->format == SPURS_VENC_NV12) {
		stage_plane(e->stage + e->cb_off, e->c_pitch, e->coded_w / 2, e->coded_h / 2, f->data[1], f->pitch[1],
			    c->width / 2, c->height / 2, 2);
	} else {
		stage_plane(e->stage + e->cb_off, e->c_pitch, e->coded_w / 2, e->coded_h / 2, f->data[1], f->pitch[1],
			    c->width / 2, c->height / 2, 1);
		stage_plane(e->stage + e->cr_off, e->c_pitch, e->coded_w / 2, e->coded_h / 2, f->data[2], f->pitch[2],
			    c->width / 2, c->height / 2, 1);
	}
	ret = spurs_write(e->s, e->in_mem, VENC_PAR_SIZE + slot * e->slot_size, e->stage, e->slot_size);

	pthread_mutex_lock(&e->lock);
	if (!ret)
		ret = note_pts(e, f->pts);
	if (!ret)
		ret = send_cmd(e, VENC_CMD_PICTURE, slot);
	if (!ret)
		e->sent++;
	else
		e->slot_busy[slot] = 0;
	pthread_mutex_unlock(&e->lock);
	return ret > 0 ? -EIO : ret;
}

int spurs_venc_flush(struct spurs_venc *e)
{
	int ret;

	pthread_mutex_lock(&e->lock);
	ret = e->error ? e->error : send_cmd(e, VENC_CMD_FLUSH, 0);
	if (!ret) {
		e->flushes++;
		e->in_stream = 0;
	}
	pthread_mutex_unlock(&e->lock);
	return ret > 0 ? -EIO : ret;
}

int spurs_venc_get_packet(struct spurs_venc *e, int timeout_ms, struct spurs_venc_packet *p)
{
	struct timespec ts;
	int ret = 0;

	if (timeout_ms >= 0)
		deadline(&ts, timeout_ms);
	pthread_mutex_lock(&e->lock);
	while (!e->npkts && !e->ends && !e->error && !ret)
		ret = timeout_ms ? wait_cond(e, timeout_ms > 0 ? &ts : NULL) : -ETIMEDOUT;
	if (e->npkts) {
		*p = e->pkts[0];
		memmove(e->pkts, e->pkts + 1, --e->npkts * sizeof(*e->pkts));
		ret = 0;
	} else if (e->ends) {
		e->ends--;
		ret = 1;
	} else if (!ret) {
		ret = e->error;
	}
	pthread_mutex_unlock(&e->lock);
	return ret;
}

void spurs_venc_packet_free(struct spurs_venc_packet *p)
{
	free(p->data);
	p->data = NULL;
	p->size = 0;
}

uint64_t spurs_venc_version(struct spurs_venc *e)
{
	uint64_t v;

	pthread_mutex_lock(&e->lock);
	v = e->version;
	pthread_mutex_unlock(&e->lock);
	return v;
}

void spurs_venc_service_info(struct spurs_venc *e, uint32_t reply[17])
{
	pthread_mutex_lock(&e->lock);
	memcpy(reply, e->reply, sizeof(e->reply));
	pthread_mutex_unlock(&e->lock);
}

unsigned int spurs_venc_status(struct spurs_venc *e, uint64_t *last)
{
	unsigned int n;

	pthread_mutex_lock(&e->lock);
	n = e->nstatus;
	if (last)
		*last = e->last_status;
	pthread_mutex_unlock(&e->lock);
	return n;
}
