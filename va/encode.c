// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine VA-API driver: encoding on the hardware encoders.
 *
 * The encoders choose picture types and write the stream headers themselves;
 * the VA client codes I and P pictures in display order, its sequence and
 * rate control parameters become the libspurs encoder configuration. Each
 * picture is copied to the card in vaEndPicture with a tag as PTS, a thread
 * per context puts each coded picture into the coded buffer the tag names.
 * The encoder outputs a picture only when the fourth after it arrives: a
 * coded buffer waited for that cannot complete otherwise ends the stream,
 * the next picture starts a new one with an IDR picture.
 * Interlaced H.264 is coded as field pairs. The surface holds both fields:
 * the client's first field picture has the frame encoded, the second one
 * only names the coded buffer for its half. The buffers are in coding order,
 * with bottom field first display that is the top field, then the bottom one.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "spurs_venc.h"
#include "spurs_va.h"

#define ENC_DELAY	4	/* picture n comes out with input picture n + 4 (measured) */
#define ENC_MIN		4	/* shorter streams give no output (measured) */
#define GRACE_MS	20	/* for another thread to submit the pictures a waited one needs */
#define STALL_MS	500
#define FLUSH_MS	3000
#define POLL_MS		50

struct epic {
	uint64_t tag, stream;
	uint32_t idx;
	VABufferID buf;
	int fields;			/* buf takes the first field, buf2 the second */
	VABufferID buf2;		/* VA_INVALID_ID until the client's second field */
};

struct enc {
	struct drv *drv;
	VAContextID id;
	int codec, profile, vbr;
	pthread_t thread;
	int quit, refs, error;
	pthread_mutex_t feed_lock;	/* encoding, flushing, reopening; taken before the drv lock */
	pthread_mutex_t venc_lock;	/* the handle against the receiver; never with the drv lock */
	struct spurs_venc *venc;
	struct spurs_venc_config cfg;
	uint8_t *pad;

	/* the picture being assembled, the last parameters */
	VASurfaceID target;
	int have_seq, have_pic, slice_type;
	union {
		VAEncSequenceParameterBufferH264 h264;
		VAEncSequenceParameterBufferMPEG2 mpeg2;
	} seq;
	union {
		VAEncPictureParameterBufferH264 h264;
		VAEncPictureParameterBufferMPEG2 mpeg2;
	} pic;
	struct {
		int open, bottom;	/* a first field without its second, its parity */
		uint64_t tag;
		VASurfaceID target;
		uint8_t *data;		/* the second field when it came out before the client's */
		size_t size;
	} field;
	VAEncMiscParameterRateControl rc;
	int have_rc;
	uint32_t framerate;

	/* streams: flushed ones and those whose end came out */
	uint64_t next_tag, stream, ends, progress, last_submit;
	uint32_t stream_n;
	struct epic *pend;
	unsigned int npend, pend_alloc;
};

static void coded_start(struct enc *c, struct buffer *b, uint64_t tag)
{
	free(b->seg.buf);
	memset(&b->seg, 0, sizeof(b->seg));
	b->coded = CODED_PENDING;
	b->enc = c->id;
	b->tag = tag;
}

static void coded_done(struct enc *c, VABufferID id, uint64_t tag, uint8_t *data, size_t size)
{
	struct buffer *b = heap_get(&c->drv->buffers, id);

	if (b && b->type == VAEncCodedBufferType && b->coded == CODED_PENDING && b->enc == c->id &&
	    b->tag == tag) {
		free(b->seg.buf);
		memset(&b->seg, 0, sizeof(b->seg));
		b->seg.buf = data;
		b->seg.size = size;
		b->coded = data ? CODED_READY : CODED_ERROR;
		data = NULL;
	}
	free(data);
}

/* a coded picture, or NULL for a lost one, into the buffers waiting for it */
static void epic_done(struct enc *c, const struct epic *e, uint8_t *data, size_t size, size_t field_size)
{
	if (e->fields) {
		size_t n = data && field_size < size ? size - field_size : 0;
		uint8_t *second = n && field_size ? malloc(n) : NULL;

		if (second) {
			memcpy(second, data + field_size, n);
			size = field_size;
		}
		if (e->buf2 != VA_INVALID_ID) {
			coded_done(c, e->buf2, e->tag, second, n);
		} else if (c->field.open && c->field.tag == e->tag) {
			c->field.data = second;
			c->field.size = n;
		} else {
			free(second);
		}
	}
	coded_done(c, e->buf, e->tag, data, size);
}

/* pictures that can not come any more: those of ended streams, or all */
static void fail_pend(struct enc *c, int all)
{
	unsigned int i;

	for (i = 0; i < c->npend;) {
		if (all || c->pend[i].stream < c->ends) {
			epic_done(c, &c->pend[i], NULL, 0, 0);
			c->pend[i] = c->pend[--c->npend];
		} else {
			i++;
		}
	}
	pthread_cond_broadcast(&c->drv->cond);
}

static struct epic *pend_find(struct enc *c, uint64_t tag)
{
	unsigned int i;

	for (i = 0; i < c->npend; i++)
		if (c->pend[i].tag == tag)
			return &c->pend[i];
	return NULL;
}

static void deliver(struct enc *c, struct spurs_venc_packet *p)
{
	struct epic *e = pend_find(c, p->pts);

	if (e) {
		epic_done(c, e, p->data, p->size, p->field_size);
		p->data = NULL;
		*e = c->pend[--c->npend];
	}
	spurs_venc_packet_free(p);
	c->progress = now_ms();
	pthread_cond_broadcast(&c->drv->cond);
}

static void *rx_thread(void *arg)
{
	struct enc *c = arg;
	struct drv *drv = c->drv;

	for (;;) {
		struct spurs_venc_packet p;
		int ret = -ETIMEDOUT, have;

		pthread_mutex_lock(&c->venc_lock);
		have = c->venc != NULL;
		if (have)
			ret = spurs_venc_get_packet(c->venc, POLL_MS, &p);
		pthread_mutex_unlock(&c->venc_lock);

		pthread_mutex_lock(&drv->lock);
		if (c->quit) {
			pthread_mutex_unlock(&drv->lock);
			if (!ret)
				spurs_venc_packet_free(&p);
			break;
		}
		if (!ret) {
			deliver(c, &p);
		} else if (ret == 1) {
			c->ends++;
			c->progress = now_ms();
			fail_pend(c, 0);
		} else if (ret != -ETIMEDOUT && !c->error) {
			fprintf(stderr, "spurs_drv_video: encoder failed: %s\n", spurs_strerror(ret));
			c->error = ret;
			fail_pend(c, 1);
		}
		if (!have || c->error)
			drv_wait(drv, POLL_MS);
		pthread_mutex_unlock(&drv->lock);
	}
	return NULL;
}

VAStatus enc_create(struct drv *drv, VAProfile profile, uint32_t rc_mode, struct enc **out)
{
	struct enc *c = calloc(1, sizeof(*c));

	if (!c)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	c->drv = drv;
	c->codec = profile == VAProfileMPEG2Simple || profile == VAProfileMPEG2Main ? SPURS_VENC_MPEG2 :
		   SPURS_VENC_H264;
	c->profile = profile == VAProfileH264ConstrainedBaseline ? 66 : profile == VAProfileH264Main ? 77 : 100;
	c->vbr = rc_mode == VA_RC_VBR;
	c->target = VA_INVALID_ID;
	pthread_mutex_init(&c->feed_lock, NULL);
	pthread_mutex_init(&c->venc_lock, NULL);
	if (pthread_create(&c->thread, NULL, rx_thread, c)) {
		pthread_mutex_destroy(&c->feed_lock);
		pthread_mutex_destroy(&c->venc_lock);
		free(c);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	*out = c;
	return VA_STATUS_SUCCESS;
}

void enc_set_id(struct enc *c, VAContextID id)
{
	c->id = id;
}

void enc_detach(struct enc *c)
{
	while (c->refs)
		drv_wait(c->drv, POLL_MS);
	c->quit = 1;
	fail_pend(c, 1);
}

void enc_destroy(struct enc *c)
{
	pthread_join(c->thread, NULL);
	if (c->venc)
		spurs_venc_close(c->venc);
	pthread_mutex_destroy(&c->feed_lock);
	pthread_mutex_destroy(&c->venc_lock);
	free(c->field.data);
	free(c->pend);
	free(c->pad);
	free(c);
}

VAStatus enc_begin(struct enc *c, VASurfaceID target)
{
	if (!heap_get(&c->drv->surfaces, target))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	c->target = target;
	c->have_pic = 0;
	c->slice_type = -1;
	return VA_STATUS_SUCCESS;
}

static VAStatus misc_param(struct enc *c, const uint8_t *data, size_t total)
{
	const VAEncMiscParameterBuffer *m = (const void *)data;
	size_t left = total - sizeof(*m);

	if (total < sizeof(*m))
		return VA_STATUS_ERROR_INVALID_BUFFER;
	switch (m->type) {
	case VAEncMiscParameterTypeRateControl:
		if (left < sizeof(c->rc))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&c->rc, m->data, sizeof(c->rc));
		c->have_rc = 1;
		break;
	case VAEncMiscParameterTypeFrameRate:
		if (left < sizeof(VAEncMiscParameterFrameRate))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		c->framerate = ((const VAEncMiscParameterFrameRate *)m->data)->framerate;
		break;
	default:
		/* HRD (the encoder takes the CPB / VBV size of the level), quality, ... */
		break;
	}
	return VA_STATUS_SUCCESS;
}

VAStatus enc_render(struct enc *c, struct buffer *b)
{
	const int h264 = c->codec == SPURS_VENC_H264;
	size_t total = (size_t)b->size * b->num;

	if (!b->data)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	switch (b->type) {
	case VAEncSequenceParameterBufferType:
		if (total < (h264 ? sizeof(c->seq.h264) : sizeof(c->seq.mpeg2)))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&c->seq, b->data, h264 ? sizeof(c->seq.h264) : sizeof(c->seq.mpeg2));
		c->have_seq = 1;
		return VA_STATUS_SUCCESS;
	case VAEncPictureParameterBufferType:
		if (total < (h264 ? sizeof(c->pic.h264) : sizeof(c->pic.mpeg2)))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&c->pic, b->data, h264 ? sizeof(c->pic.h264) : sizeof(c->pic.mpeg2));
		c->have_pic = 1;
		return VA_STATUS_SUCCESS;
	case VAEncSliceParameterBufferType:
		if (h264 && total >= sizeof(VAEncSliceParameterBufferH264) && c->slice_type < 0)
			c->slice_type = ((const VAEncSliceParameterBufferH264 *)b->data)->slice_type;
		return VA_STATUS_SUCCESS;
	case VAEncMiscParameterBufferType:
		return misc_param(c, b->data, total);
	case VAIQMatrixBufferType:
	case VAQMatrixBufferType:
		/* the encoder uses its default matrices */
		return VA_STATUS_SUCCESS;
	default:
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	}
}

/* the largest I picture distance the encoder takes that divides the client's, so its I pictures stay I */
static uint32_t gop_length(uint32_t period, uint32_t max)
{
	uint32_t g;

	if (!period)
		return max;
	for (g = period < max ? period : max; period % g; g--)
		;
	return g;
}

/* H.264 Table E-1 */
static const uint8_t sar[17][2] = {
	{ 0, 0 }, { 1, 1 }, { 12, 11 }, { 10, 11 }, { 16, 11 }, { 40, 33 }, { 24, 11 }, { 20, 11 }, { 32, 11 },
	{ 80, 33 }, { 18, 11 }, { 15, 11 }, { 64, 33 }, { 160, 99 }, { 4, 3 }, { 3, 2 }, { 2, 1 },
};

/* display aspect for libspurs: 2 4:3, 3 16:9, 0 square pixels / other */
static int aspect(uint32_t sw, uint32_t sh, uint32_t w, uint32_t h)
{
	double dar;

	if (!sw || !sh || sw == sh)
		return 0;
	dar = (double)sw * w / ((double)sh * h);
	if (fabs(dar - 4.0 / 3) < 0.01)
		return 2;
	if (fabs(dar - 16.0 / 9) < 0.01)
		return 3;
	return 0;
}

static void mpeg2_rate(float f, uint32_t *num, uint32_t *den)
{
	static const uint32_t r[8][2] = {
		{ 24000, 1001 }, { 24, 1 }, { 25, 1 }, { 30000, 1001 }, { 30, 1 }, { 50, 1 }, { 60000, 1001 }, { 60, 1 },
	};
	unsigned int i;

	for (i = 0; i < 8; i++)
		if (fabs(f - (double)r[i][0] / r[i][1]) < 0.01) {
			*num = r[i][0];
			*den = r[i][1];
			return;
		}
	*num = (uint32_t)lround(f);
	*den = 1;
}

/* H.264: 0 frame, 1 top, 2 bottom field picture */
static int field_picture(const struct enc *c)
{
	uint32_t f = c->pic.h264.CurrPic.flags & (VA_PICTURE_H264_TOP_FIELD | VA_PICTURE_H264_BOTTOM_FIELD);

	if (c->codec != SPURS_VENC_H264)
		return 0;
	return f == VA_PICTURE_H264_TOP_FIELD ? 1 : f == VA_PICTURE_H264_BOTTOM_FIELD ? 2 : 0;
}

static VAStatus build_config(struct enc *c, struct spurs_venc_config *cfg)
{
	uint32_t bits = 0, avg, max;

	memset(cfg, 0, sizeof(*cfg));
	cfg->codec = c->codec;
	cfg->format = SPURS_VENC_NV12;
	cfg->vbr = c->vbr;
	if (c->codec == SPURS_VENC_H264) {
		const VAEncSequenceParameterBufferH264 *s = &c->seq.h264;
		static const uint8_t levels[] = { 11, 12, 13, 20, 21, 22, 30, 31, 32, 40, 41 };
		const VAPictureH264 *cur = &c->pic.h264.CurrPic;
		const int field = field_picture(c);
		unsigned int i, crop_y;

		if (s->seq_fields.bits.chroma_format_idc != 1)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		cfg->interlaced = !s->seq_fields.bits.frame_mbs_only_flag;
		if (cfg->interlaced ? c->profile == 66 || s->seq_fields.bits.mb_adaptive_frame_field_flag : field)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		cfg->bottom_field_first = cfg->interlaced &&
					  (field ? field == 2 : cur->BottomFieldOrderCnt < cur->TopFieldOrderCnt);
		crop_y = cfg->interlaced ? 4 : 2;
		cfg->width = 16 * s->picture_width_in_mbs;
		cfg->height = 16 * s->picture_height_in_mbs;
		if (s->frame_cropping_flag) {
			if (s->frame_crop_left_offset || s->frame_crop_top_offset ||
			    2 * s->frame_crop_right_offset >= cfg->width || crop_y * s->frame_crop_bottom_offset >= cfg->height)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			cfg->width -= 2 * s->frame_crop_right_offset;
			cfg->height -= crop_y * s->frame_crop_bottom_offset;
		}
		cfg->gop = gop_length(s->intra_period, 1023);
		cfg->profile = c->profile;
		for (i = 0; i < sizeof(levels); i++)
			if (levels[i] == s->level_idc && (!cfg->interlaced || levels[i] >= 21))
				cfg->level = s->level_idc;
		cfg->cavlc = !c->pic.h264.pic_fields.bits.entropy_coding_mode_flag;
		if (s->vui_parameters_present_flag && s->vui_fields.bits.timing_info_present_flag &&
		    s->num_units_in_tick) {
			cfg->fps_num = s->time_scale;
			cfg->fps_den = 2 * s->num_units_in_tick;
		}
		if (s->vui_parameters_present_flag && s->vui_fields.bits.aspect_ratio_info_present_flag)
			cfg->aspect = s->aspect_ratio_idc == 255 ?
				      aspect(s->sar_width, s->sar_height, cfg->width, cfg->height) :
				      s->aspect_ratio_idc < 17 ? aspect(sar[s->aspect_ratio_idc][0],
									sar[s->aspect_ratio_idc][1], cfg->width,
									cfg->height) : 0;
		bits = s->bits_per_second;
	} else {
		const VAEncSequenceParameterBufferMPEG2 *s = &c->seq.mpeg2;
		unsigned int level = s->sequence_extension.bits.profile_and_level_indication & 15;

		const uint32_t frame = 3;

		cfg->interlaced = !s->sequence_extension.bits.progressive_sequence;
		if (cfg->interlaced && c->pic.mpeg2.picture_coding_extension.bits.picture_structure != frame)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		cfg->bottom_field_first = cfg->interlaced &&
					  !c->pic.mpeg2.picture_coding_extension.bits.top_field_first;
		cfg->width = s->picture_width;
		cfg->height = s->picture_height;
		cfg->gop = gop_length(s->intra_period, 18);
		cfg->closed_gop = 1;
		if (level == 4 || level == 6 || level == 8)
			cfg->level = level;
		mpeg2_rate(s->frame_rate, &cfg->fps_num, &cfg->fps_den);
		cfg->aspect = s->aspect_ratio_information == 2 || s->aspect_ratio_information == 3 ?
			      s->aspect_ratio_information : 0;
		bits = s->bits_per_second;
	}
	cfg->idr_interval = cfg->gop;
	if (c->framerate & 0xffff) {
		cfg->fps_num = c->framerate & 0xffff;
		cfg->fps_den = c->framerate >> 16 ? c->framerate >> 16 : 1;
	}
	if (!cfg->fps_num || !cfg->fps_den)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	/* VBR: the peak and the average as its percentage */
	if (c->have_rc && c->rc.bits_per_second)
		bits = c->rc.bits_per_second;
	max = bits / 1000;
	avg = c->vbr && c->have_rc && c->rc.target_percentage && c->rc.target_percentage < 100 ?
	      (uint32_t)((uint64_t)bits * c->rc.target_percentage / 100000) : max;
	cfg->bitrate = avg;
	cfg->max_bitrate = c->vbr ? max : 0;
	return VA_STATUS_SUCCESS;
}

/* feed_lock and drv lock held: one picture, a tag without a coded buffer pads */
static int submit(struct enc *c, struct surface *s, uint64_t tag)
{
	struct drv *drv = c->drv;
	struct spurs_venc_frame f = { .pts = (int64_t)tag };
	int ret;

	if (s) {
		f.data[0] = s->map;
		f.data[1] = s->map + (size_t)s->pitch * s->rows;
		f.pitch[0] = f.pitch[1] = s->pitch;
		s->busy++;
	} else {
		f.data[0] = c->pad;
		f.data[1] = c->pad + (size_t)c->cfg.width * c->cfg.height;
		f.pitch[0] = f.pitch[1] = c->cfg.width;
	}
	pthread_mutex_unlock(&drv->lock);
	ret = spurs_venc_encode(c->venc, &f);
	pthread_mutex_lock(&drv->lock);
	if (s)
		s->busy--;
	if (!ret) {
		c->stream_n++;
		c->last_submit = c->progress = now_ms();
	}
	return ret;
}

/* feed_lock and drv lock held: ends the stream, padded to the shortest the encoder codes */
static int end_stream(struct enc *c)
{
	struct drv *drv = c->drv;
	int ret = 0;

	if (!c->venc || !c->stream_n)
		return 0;
	if (c->stream_n < ENC_MIN && !c->pad) {
		size_t n = (size_t)c->cfg.width * c->cfg.height;

		c->pad = malloc(n * 3 / 2);
		if (!c->pad)
			return -ENOMEM;
		memset(c->pad, 0x80, n * 3 / 2);
	}
	while (!ret && c->stream_n < ENC_MIN)
		ret = submit(c, NULL, c->next_tag++);
	if (!ret) {
		pthread_mutex_unlock(&drv->lock);
		ret = spurs_venc_flush(c->venc);
		pthread_mutex_lock(&drv->lock);
	}
	c->stream++;
	c->stream_n = 0;
	c->progress = now_ms();
	return ret;
}

/* feed_lock and drv lock held: everything out, the encoder closed */
static void close_encoder(struct enc *c)
{
	struct drv *drv = c->drv;
	struct spurs_venc *v;
	uint64_t end;

	if (!c->venc)
		return;
	if (!c->error && !end_stream(c)) {
		end = now_ms() + FLUSH_MS;
		while (c->ends < c->stream && !c->error && now_ms() < end)
			drv_wait(drv, end - now_ms());
	}
	if (c->ends < c->stream)
		fprintf(stderr, "spurs_drv_video: the encoder did not end the stream\n");
	c->ends = c->stream;
	fail_pend(c, 1);
	pthread_mutex_unlock(&drv->lock);
	pthread_mutex_lock(&c->venc_lock);
	v = c->venc;
	c->venc = NULL;
	pthread_mutex_unlock(&c->venc_lock);
	spurs_venc_close(v);
	pthread_mutex_lock(&drv->lock);
	free(c->pad);
	c->pad = NULL;
	c->error = 0;
}

/* feed_lock and drv lock held */
static VAStatus open_encoder(struct enc *c, const struct spurs_venc_config *cfg)
{
	struct drv *drv = c->drv;
	struct spurs_venc *v = NULL;
	int ret;

	close_encoder(c);
	pthread_mutex_unlock(&drv->lock);
	ret = spurs_venc_open(drv->s, cfg, &v);
	if (!ret) {
		pthread_mutex_lock(&c->venc_lock);
		c->venc = v;
		pthread_mutex_unlock(&c->venc_lock);
	}
	pthread_mutex_lock(&drv->lock);
	if (ret) {
		fprintf(stderr, "spurs_drv_video: no encoder for %ux%u: %s\n", cfg->width, cfg->height,
			spurs_strerror(ret));
		return ret == SP3_RC_RESOURCE_NOT_AVAILABLE || ret == -EBUSY ? VA_STATUS_ERROR_HW_BUSY :
		       ret == -EINVAL ? VA_STATUS_ERROR_INVALID_PARAMETER : VA_STATUS_ERROR_OPERATION_FAILED;
	}
	c->cfg = *cfg;
	return VA_STATUS_SUCCESS;
}

static int key_requested(const struct enc *c)
{
	if (c->codec == SPURS_VENC_MPEG2)
		return c->pic.mpeg2.picture_type == VAEncPictureTypeIntra;
	return c->pic.h264.pic_fields.bits.idr_pic_flag || c->slice_type % 5 == 2 || c->slice_type % 5 == 4;
}

/* feed_lock and drv lock held: the frame went in with the first field */
static VAStatus second_field(struct enc *c, VABufferID coded)
{
	struct epic *e = pend_find(c, c->field.tag);

	c->field.open = 0;
	if (e && e->buf == coded)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	coded_start(c, heap_get(&c->drv->buffers, coded), c->field.tag);
	if (e) {
		e->buf2 = coded;
	} else {
		coded_done(c, coded, c->field.tag, c->field.data, c->field.size);
		c->field.data = NULL;
	}
	return VA_STATUS_SUCCESS;
}

/* feed_lock and drv lock held */
static VAStatus encode_picture(struct enc *c, VABufferID coded)
{
	struct drv *drv = c->drv;
	struct surface *s = heap_get(&drv->surfaces, c->target);
	const int field = field_picture(c);
	struct spurs_venc_config cfg;
	struct epic *e;
	uint64_t tag;
	VAStatus st;
	int ret;

	c->field.open = 0;
	free(c->field.data);
	c->field.data = NULL;
	st = build_config(c, &cfg);
	if (!st && (s->width < cfg.width || s->height < cfg.height))
		st = VA_STATUS_ERROR_INVALID_SURFACE;
	if (!st && (!c->venc || c->error || memcmp(&cfg, &c->cfg, sizeof(cfg))))
		st = open_encoder(c, &cfg);
	/* the client's I pictures: the encoder's I picture distance divides theirs, a new stream otherwise */
	if (!st && c->stream_n % c->cfg.gop && key_requested(c) && end_stream(c))
		st = VA_STATUS_ERROR_OPERATION_FAILED;
	if (!st && c->npend == c->pend_alloc) {
		unsigned int n = c->pend_alloc ? 2 * c->pend_alloc : 16;
		struct epic *p = realloc(c->pend, n * sizeof(*p));

		if (p) {
			c->pend = p;
			c->pend_alloc = n;
		} else {
			st = VA_STATUS_ERROR_ALLOCATION_FAILED;
		}
	}
	if (!st) {
		tag = c->next_tag++;
		e = &c->pend[c->npend++];
		e->tag = tag;
		e->stream = c->stream;
		e->idx = c->stream_n;
		e->buf = coded;
		e->fields = field != 0;
		e->buf2 = VA_INVALID_ID;
		c->field.open = e->fields;
		c->field.bottom = field == 2;
		c->field.tag = tag;
		c->field.target = c->target;
		coded_start(c, heap_get(&drv->buffers, coded), tag);
		ret = submit(c, heap_get(&drv->surfaces, c->target), tag);
		if (ret) {
			fprintf(stderr, "spurs_drv_video: encoding failed: %s\n", spurs_strerror(ret));
			c->field.open = 0;
			e = pend_find(c, tag);
			if (e) {
				epic_done(c, e, NULL, 0, 0);
				*e = c->pend[--c->npend];
			}
			st = VA_STATUS_ERROR_ENCODING_ERROR;
		}
	}
	return st;
}

VAStatus enc_end(struct enc *c)
{
	struct drv *drv = c->drv;
	struct buffer *b;
	VABufferID coded;
	VAStatus st;
	int field;

	c->refs++;
	pthread_mutex_unlock(&drv->lock);
	pthread_mutex_lock(&c->feed_lock);
	pthread_mutex_lock(&drv->lock);
	coded = c->codec == SPURS_VENC_H264 ? c->pic.h264.coded_buf : c->pic.mpeg2.coded_buf;
	b = heap_get(&drv->buffers, coded);
	field = field_picture(c);
	if (!c->have_seq || !c->have_pic)
		st = VA_STATUS_ERROR_INVALID_PARAMETER;
	else if (!b || b->type != VAEncCodedBufferType)
		st = VA_STATUS_ERROR_INVALID_BUFFER;
	else if (!heap_get(&drv->surfaces, c->target))
		st = VA_STATUS_ERROR_INVALID_SURFACE;
	else if (c->field.open && c->field.target == c->target && field == (c->field.bottom ? 1 : 2))
		st = second_field(c, coded);
	else
		st = encode_picture(c, coded);
	c->target = VA_INVALID_ID;
	c->have_pic = 0;
	c->refs--;
	pthread_cond_broadcast(&drv->cond);
	pthread_mutex_unlock(&c->feed_lock);
	return st;
}

/* drv lock held: the stream ended when the picture can not come out otherwise */
static void check_stall(struct enc *c, uint64_t tag, uint64_t since)
{
	struct drv *drv = c->drv;
	const struct epic *e = pend_find(c, tag);
	uint64_t now = now_ms(), stream;
	int held;

	if (!e)
		return;
	if (c->progress > since)
		since = c->progress;
	if (e->stream != c->stream) {
		if (now - since >= FLUSH_MS) {
			fprintf(stderr, "spurs_drv_video: the encoder did not end the stream\n");
			epic_done(c, e, NULL, 0, 0);
			c->pend[e - c->pend] = c->pend[--c->npend];
		}
		return;
	}
	held = c->stream_n - e->idx <= ENC_DELAY;
	if (!(held && now - c->last_submit >= GRACE_MS) && now - since < STALL_MS)
		return;
	stream = c->stream;
	c->refs++;
	pthread_mutex_unlock(&drv->lock);
	pthread_mutex_lock(&c->feed_lock);
	pthread_mutex_lock(&drv->lock);
	if (c->stream == stream && !c->quit && !c->error && pend_find(c, tag) && end_stream(c))
		fprintf(stderr, "spurs_drv_video: ending the stream failed\n");
	c->refs--;
	pthread_cond_broadcast(&drv->cond);
	pthread_mutex_unlock(&c->feed_lock);
}

VAStatus coded_wait(struct drv *drv, VABufferID id, uint64_t timeout_ns)
{
	const uint64_t start = now_ms();
	const uint64_t limit = timeout_ns == VA_TIMEOUT_INFINITE ? UINT64_MAX : start + timeout_ns / 1000000;

	for (;;) {
		struct buffer *b = heap_get(&drv->buffers, id);
		struct enc *c;
		uint64_t now;

		if (!b || b->type != VAEncCodedBufferType)
			return VA_STATUS_ERROR_INVALID_BUFFER;
		if (b->coded != CODED_PENDING)
			return b->coded == CODED_ERROR ? VA_STATUS_ERROR_ENCODING_ERROR : VA_STATUS_SUCCESS;
		c = heap_get(&drv->encoders, b->enc);
		if (!c) {
			b->coded = CODED_ERROR;
			continue;
		}
		check_stall(c, b->tag, start);
		b = heap_get(&drv->buffers, id);
		if (!b || b->coded != CODED_PENDING)
			continue;
		now = now_ms();
		if (now >= limit)
			return VA_STATUS_ERROR_TIMEDOUT;
		drv_wait(drv, limit - now < GRACE_MS / 2 ? limit - now : GRACE_MS / 2);
	}
}
