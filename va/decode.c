// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine VA-API driver: VA-API pictures to the stateful hardware decoders.
 *
 * Each VA picture (field) becomes one access unit with the headers rebuilt
 * in front of its slices, fed with a PTS that tags the render target. The
 * decoder outputs in display order, a thread per context copies each picture
 * into the surface its PTS names. A surface waited for while nothing more
 * is submitted or decoded is held back by the decoder (the end of a stream,
 * a client syncing earlier than the decoder outputs, a picture dropped for
 * a reorder depth too low): the decoder is flushed, and the access units
 * since the I picture before the last are fed again to restore its
 * references, pictures still waited for with their tags, the others discarded.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "spurs_vdec.h"
#include "bitstream.h"
#include "spurs_va.h"

#define TAG_MASK	((1ull << 33) - 1)
#define STALL_MS	200
#define PUSH_OUT_MS	20	/* VC-1 */
#define VC1_LAG		3	/* access units the decoder wants behind a picture */
#define FLUSH_MS	3000
#define POLL_MS		100
#define HISTORY_MAX	(32 << 20)
/* a picture this many tags older than one output can not come any more */
#define LOST_WINDOW	(2 * H264_MAX_DPB)

struct slice {
	size_t off, size;
	uint32_t flag;
	unsigned int l0, l1, vpos;
	int bound;
};

struct pend {
	uint64_t tag;
	VASurfaceID surface;
};

struct au {
	size_t off, size;
	size_t sps_off, sps_len;	/* H.264: its SPS, rebuilt when fed again */
	uint64_t tag;
};

struct picinfo {
	int field, bottom, second, skip, idr;
};

struct ctx {
	struct drv *drv;
	VAContextID id;
	int codec;
	struct spurs_vdec *vd;
	pthread_t thread;
	int quit, refs;
	pthread_mutex_t feed_lock;	/* feeding and flushing, taken before the drv lock */

	/* the picture being assembled */
	VASurfaceID target;
	int have_pic;
	union {
		VAPictureParameterBufferH264 h264;
		VAPictureParameterBufferMPEG2 mpeg2;
		VAPictureParameterBufferVC1 vc1;
	} pic;
	VAIQMatrixBufferH264 iq;
	uint8_t intra[64], non_intra[64];
	struct slice *slices;
	unsigned int nslices, slices_alloc;
	struct bytes data;
	size_t last_data;

	/* the stream fed */
	struct bytes au, sps, pps, tmp;
	int need_headers, need_key, leading;
	int32_t key_poc;
	unsigned int profile_idc, l0_default, l1_default;
	unsigned int reorder, reorder_seen;
	int32_t pocs[H264_MAX_DPB + 1];
	unsigned int npocs, poc_next;
	VAPictureParameterBufferH264 sps_pic;	/* of the SPS sent last */
	size_t sps_off, sps_len;		/* in the access unit built */
	unsigned int seq_width, seq_height;
	uint8_t dec_intra[64], dec_non_intra[64];
	unsigned int tr_anchor, tr_prev, tr_last, nb;
	VASurfaceID last_surface;
	int last_field, last_bottom, last_skipped, warned;
	int postprocflag;			/* VC-1 */
	struct bytes first;			/* VC-1: a first field, the decoder takes both as one unit */
	uint64_t first_tag;
	VASurfaceID first_surface;
	uint64_t last_tag, next_tag;

	/* the access units since the I picture before the last, fed again after a flush */
	struct bytes history;
	struct au *aus;
	unsigned int naus, aus_alloc, last_i;
	int history_ok, replay;

	/* pictures expected from the decoder */
	struct pend *pend;
	unsigned int npend, pend_alloc;
	uint64_t progress, ends;
	int pushed_out;				/* VC-1: since the last access unit */
	int error;
};

static void picture_done(struct drv *drv, VASurfaceID id, uint64_t tag, VAContextID ctx, int lost)
{
	struct surface *s = heap_get(&drv->surfaces, id);

	if (s && s->pending && s->tag == tag && s->ctx == ctx) {
		s->pending = 0;
		s->lost = lost;
		s->wait_since = 0;
	}
}

static void fail_pending(struct ctx *c)
{
	while (c->npend) {
		c->npend--;
		picture_done(c->drv, c->pend[c->npend].surface, c->pend[c->npend].tag, c->id, 1);
	}
	pthread_cond_broadcast(&c->drv->cond);
}

static void pend_remove(struct ctx *c, uint64_t tag)
{
	unsigned int i;

	for (i = 0; i < c->npend; i++)
		if (c->pend[i].tag == tag) {
			c->pend[i] = c->pend[--c->npend];
			return;
		}
}

/* the surface gets the picture of a new tag, the one it waited for is not needed any more */
static VAStatus retarget(struct ctx *c, struct surface *s, VASurfaceID id, uint64_t tag, int skip)
{
	if (s->pending) {
		struct ctx *owner = heap_get(&c->drv->contexts, s->ctx);

		if (owner)
			pend_remove(owner, s->tag);
	}
	s->ctx = c->id;
	s->tag = tag;
	s->pending = !skip;
	s->lost = skip;
	s->wait_since = 0;
	if (skip)
		return VA_STATUS_SUCCESS;
	if (c->npend == c->pend_alloc) {
		unsigned int n = c->pend_alloc ? 2 * c->pend_alloc : 16;
		struct pend *p = realloc(c->pend, n * sizeof(*p));

		if (!p) {
			s->pending = 0;
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		}
		c->pend = p;
		c->pend_alloc = n;
	}
	c->pend[c->npend].tag = tag;
	c->pend[c->npend++].surface = id;
	return VA_STATUS_SUCCESS;
}

void surface_forget(struct drv *drv, struct surface *s)
{
	while (s->busy)
		drv_wait(drv, POLL_MS);
	if (s->pending) {
		struct ctx *c = heap_get(&drv->contexts, s->ctx);

		if (c)
			pend_remove(c, s->tag);
		s->pending = 0;
	}
}

/* drv lock held, dropped while copying */
static void deliver(struct ctx *c, const struct spurs_vdec_picture *pic)
{
	struct drv *drv = c->drv;
	VASurfaceID id = VA_INVALID_ID;
	struct surface *s = NULL;
	int lost = pic->slot == ~0u, ret = 0;
	unsigned int i;

	for (i = 0; pic->has_pts && i < c->npend; i++)
		if (c->pend[i].tag == pic->pts) {
			id = c->pend[i].surface;
			c->pend[i] = c->pend[--c->npend];
			break;
		}
	for (i = 0; id != VA_INVALID_ID && i < c->npend;) {
		uint64_t d = (pic->pts - c->pend[i].tag) & TAG_MASK;

		if (d > LOST_WINDOW && d < 1ull << 32) {
			picture_done(drv, c->pend[i].surface, c->pend[i].tag, c->id, 1);
			c->pend[i] = c->pend[--c->npend];
		} else {
			i++;
		}
	}
	if (id != VA_INVALID_ID) {
		s = heap_get(&drv->surfaces, id);
		if (s && !(s->pending && s->tag == pic->pts && s->ctx == c->id))
			s = NULL;
	}
	if (s && !lost && (pic->crop_left + pic->width > s->pitch || pic->crop_top + pic->height > s->rows)) {
		fprintf(stderr, "spurs_drv_video: %ux%u picture larger than its %ux%u surface\n",
			pic->width, pic->height, s->width, s->height);
		lost = 1;
	}
	if (s && !lost) {
		uint8_t *y = s->map + (size_t)pic->crop_top * s->pitch + pic->crop_left;
		uint8_t *uv = s->map + (size_t)s->pitch * s->rows + (size_t)(pic->crop_top / 2) * s->pitch +
			      pic->crop_left;

		s->busy++;
		pthread_mutex_unlock(&drv->lock);
		ret = spurs_vdec_read_picture(c->vd, pic, y, s->pitch, uv, s->pitch);
		spurs_vdec_release_picture(c->vd, pic);
		pthread_mutex_lock(&drv->lock);
		s->busy--;
		if (ret) {
			fprintf(stderr, "spurs_drv_video: reading a picture failed: %s\n", spurs_strerror(ret));
			lost = 1;
		}
	} else {
		pthread_mutex_unlock(&drv->lock);
		spurs_vdec_release_picture(c->vd, pic);
		pthread_mutex_lock(&drv->lock);
	}
	if (id != VA_INVALID_ID)
		picture_done(drv, id, pic->pts, c->id, lost);
	c->progress = now_ms();
	pthread_cond_broadcast(&drv->cond);
}

static void *output_thread(void *arg)
{
	struct ctx *c = arg;
	struct drv *drv = c->drv;

	for (;;) {
		struct spurs_vdec_picture pic;
		int ret = spurs_vdec_get_picture(c->vd, POLL_MS, &pic);

		pthread_mutex_lock(&drv->lock);
		if (c->quit) {
			pthread_mutex_unlock(&drv->lock);
			if (!ret)
				spurs_vdec_release_picture(c->vd, &pic);
			break;
		}
		if (!ret) {
			deliver(c, &pic);
		} else if (ret == 1) {
			c->ends++;
			c->progress = now_ms();
			pthread_cond_broadcast(&drv->cond);
		} else if (ret != -ETIMEDOUT) {
			fprintf(stderr, "spurs_drv_video: decoder failed: %s\n", spurs_strerror(ret));
			c->error = ret;
			fail_pending(c);
			pthread_mutex_unlock(&drv->lock);
			break;
		}
		pthread_mutex_unlock(&drv->lock);
	}
	return NULL;
}

VAStatus ctx_create(struct drv *drv, VAProfile profile, int width, int height, struct ctx **out)
{
	struct spurs_vdec_config cfg = { 0 };
	struct ctx *c = calloc(1, sizeof(*c));
	int ret;

	if (!c)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	c->drv = drv;
	c->codec = profile == VAProfileMPEG2Simple || profile == VAProfileMPEG2Main ? SPURS_VDEC_MPEG2 :
		   profile == VAProfileVC1Advanced ? SPURS_VDEC_VC1 : SPURS_VDEC_H264;
	c->profile_idc = profile == VAProfileH264ConstrainedBaseline ? 66 :
			 profile == VAProfileH264Main ? 77 : 100;
	c->target = c->last_surface = VA_INVALID_ID;
	c->need_headers = c->need_key = 1;
	memset(&c->iq, 16, sizeof(c->iq));
	memcpy(c->intra, mpeg2_default_intra, 64);
	memcpy(c->non_intra, mpeg2_default_non_intra, 64);
	pthread_mutex_init(&c->feed_lock, NULL);

	cfg.codec = c->codec;
	/* the context size bounds the stream: smaller services leave card memory for more streams */
	cfg.max_width = width;
	cfg.max_height = height;
	/* VA-API passes no SEI: start at any I picture, not only at IDR / recovery points */
	cfg.start_any_i = 1;
	ret = spurs_vdec_open(drv->s, &cfg, &c->vd);
	if (ret) {
		fprintf(stderr, "spurs_drv_video: no decoder: %s\n", spurs_strerror(ret));
		pthread_mutex_destroy(&c->feed_lock);
		free(c);
		return ret == SP3_RC_RESOURCE_NOT_AVAILABLE || ret == -EBUSY ? VA_STATUS_ERROR_HW_BUSY :
		       VA_STATUS_ERROR_OPERATION_FAILED;
	}
	if (pthread_create(&c->thread, NULL, output_thread, c)) {
		spurs_vdec_close(c->vd);
		pthread_mutex_destroy(&c->feed_lock);
		free(c);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	*out = c;
	return VA_STATUS_SUCCESS;
}

void ctx_set_id(struct ctx *c, VAContextID id)
{
	c->id = id;
}

static void ctx_flush(struct ctx *c, uint64_t progress);

/* before the context goes: its surfaces stay with the client, the pictures submitted are decoded */
void ctx_drain(struct ctx *c)
{
	while (c->npend && !c->error)
		ctx_flush(c, c->progress);
}

void ctx_detach(struct ctx *c)
{
	while (c->refs)
		drv_wait(c->drv, POLL_MS);
	c->quit = 1;
	fail_pending(c);
}

void ctx_destroy(struct ctx *c)
{
	pthread_join(c->thread, NULL);
	spurs_vdec_close(c->vd);
	pthread_mutex_destroy(&c->feed_lock);
	free(c->slices);
	free(c->pend);
	free(c->aus);
	bytes_free(&c->history);
	bytes_free(&c->data);
	bytes_free(&c->au);
	bytes_free(&c->first);
	bytes_free(&c->sps);
	bytes_free(&c->pps);
	bytes_free(&c->tmp);
	free(c);
}

VAStatus ctx_begin(struct ctx *c, VASurfaceID target)
{
	if (!heap_get(&c->drv->surfaces, target))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	c->target = target;
	c->have_pic = 0;
	c->nslices = 0;
	c->data.n = 0;
	c->data.err = 0;
	c->last_data = 0;
	return VA_STATUS_SUCCESS;
}

static VAStatus add_slices(struct ctx *c, const struct buffer *b)
{
	const size_t need = c->codec == SPURS_VDEC_H264 ? sizeof(VASliceParameterBufferH264) :
			    c->codec == SPURS_VDEC_VC1 ? sizeof(VASliceParameterBufferVC1) :
			    sizeof(VASliceParameterBufferMPEG2);
	unsigned int i;

	if (b->size < need)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	if (c->nslices + b->num > c->slices_alloc) {
		unsigned int n = c->slices_alloc ? 2 * c->slices_alloc : 64;
		struct slice *p;

		while (n < c->nslices + b->num)
			n *= 2;
		p = realloc(c->slices, n * sizeof(*p));
		if (!p)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		c->slices = p;
		c->slices_alloc = n;
	}
	for (i = 0; i < b->num; i++) {
		const void *e = b->data + (size_t)i * b->size;
		struct slice *sl = &c->slices[c->nslices++];

		memset(sl, 0, sizeof(*sl));
		if (c->codec == SPURS_VDEC_H264) {
			const VASliceParameterBufferH264 *p = e;

			sl->off = p->slice_data_offset;
			sl->size = p->slice_data_size;
			sl->flag = p->slice_data_flag;
			sl->l0 = p->num_ref_idx_l0_active_minus1;
			sl->l1 = p->num_ref_idx_l1_active_minus1;
		} else if (c->codec == SPURS_VDEC_VC1) {
			const VASliceParameterBufferVC1 *p = e;

			sl->off = p->slice_data_offset;
			sl->size = p->slice_data_size;
			sl->flag = p->slice_data_flag;
		} else {
			const VASliceParameterBufferMPEG2 *p = e;

			sl->off = p->slice_data_offset;
			sl->size = p->slice_data_size;
			sl->flag = p->slice_data_flag;
			sl->vpos = p->slice_vertical_position;
		}
	}
	return VA_STATUS_SUCCESS;
}

/* slice parameters refer to the slice data buffer rendered next */
static void bind_slices(struct ctx *c, size_t base)
{
	unsigned int i;

	for (i = 0; i < c->nslices; i++)
		if (!c->slices[i].bound) {
			c->slices[i].off += base;
			c->slices[i].bound = 1;
		}
}

static size_t pic_size(const struct ctx *c)
{
	return c->codec == SPURS_VDEC_H264 ? sizeof(c->pic.h264) :
	       c->codec == SPURS_VDEC_VC1 ? sizeof(c->pic.vc1) : sizeof(c->pic.mpeg2);
}

VAStatus ctx_render(struct ctx *c, struct buffer *b)
{
	size_t total = (size_t)b->size * b->num;

	if (!b->data)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	switch (b->type) {
	case VAPictureParameterBufferType:
		if (total < pic_size(c))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&c->pic, b->data, pic_size(c));
		c->have_pic = 1;
		return VA_STATUS_SUCCESS;
	case VABitPlaneBufferType:	/* the decoder parses them itself */
		return VA_STATUS_SUCCESS;
	case VAIQMatrixBufferType:
		if (c->codec == SPURS_VDEC_H264) {
			if (total < sizeof(c->iq))
				return VA_STATUS_ERROR_INVALID_BUFFER;
			memcpy(&c->iq, b->data, sizeof(c->iq));
		} else {
			const VAIQMatrixBufferMPEG2 *m = (const void *)b->data;

			if (total < sizeof(*m))
				return VA_STATUS_ERROR_INVALID_BUFFER;
			if (m->load_intra_quantiser_matrix)
				memcpy(c->intra, m->intra_quantiser_matrix, 64);
			if (m->load_non_intra_quantiser_matrix)
				memcpy(c->non_intra, m->non_intra_quantiser_matrix, 64);
		}
		return VA_STATUS_SUCCESS;
	case VASliceParameterBufferType:
		return add_slices(c, b);
	case VASliceDataBufferType:
		c->last_data = c->data.n;
		bytes_put(&c->data, b->data, total);
		bind_slices(c, c->last_data);
		return c->data.err ? VA_STATUS_ERROR_ALLOCATION_FAILED : VA_STATUS_SUCCESS;
	default:
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	}
}

/*
 * An I picture, the headers repeated: the history keeps the access units
 * from the I picture before, which pictures after this one may still refer to.
 */
static void start_history(struct ctx *c, int new_sequence)
{
	size_t off;
	unsigned int i;

	c->need_headers = 1;
	if (!c->history_ok || c->last_i > c->naus || new_sequence) {
		c->history.n = 0;
		c->history.err = 0;
		c->naus = c->last_i = 0;
		c->history_ok = 1;
		return;
	}
	off = c->last_i < c->naus ? c->aus[c->last_i].off : c->history.n;
	memmove(c->history.p, c->history.p + off, c->history.n - off);
	c->history.n -= off;
	for (i = c->last_i; i < c->naus; i++) {
		c->aus[i - c->last_i] = c->aus[i];
		c->aus[i - c->last_i].off -= off;
	}
	c->naus -= c->last_i;
	c->last_i = c->naus;
}

/* feed_lock and drv lock held */
static void add_history(struct ctx *c, uint64_t tag)
{
	if (!c->history_ok)
		return;
	if (c->naus == c->aus_alloc) {
		unsigned int n = c->aus_alloc ? 2 * c->aus_alloc : 64;
		struct au *p = realloc(c->aus, n * sizeof(*p));

		if (!p) {
			c->history_ok = 0;
			return;
		}
		c->aus = p;
		c->aus_alloc = n;
	}
	c->aus[c->naus].off = c->history.n;
	c->aus[c->naus].size = c->au.n;
	c->aus[c->naus].sps_off = c->sps_off;
	c->aus[c->naus].sps_len = c->sps_len;
	c->aus[c->naus].tag = tag;
	bytes_put(&c->history, c->au.p, c->au.n);
	c->naus++;
	if (c->history.err || c->history.n > HISTORY_MAX)
		c->history_ok = 0;
}

static size_t start_code_len(const uint8_t *p, size_t n)
{
	if (n >= 3 && !p[0] && !p[1] && p[2] == 1)
		return 3;
	if (n >= 4 && !p[0] && !p[1] && !p[2] && p[3] == 1)
		return 4;
	return 0;
}

static int slice_starts(const struct slice *sl)
{
	return sl->flag == VA_SLICE_DATA_FLAG_ALL || sl->flag == VA_SLICE_DATA_FLAG_BEGIN;
}

/* of the slice's start code; VC-1: the picture header is in front of the first slice */
static uint8_t start_code(const struct ctx *c, const struct slice *sl, int second)
{
	if (c->codec != SPURS_VDEC_VC1)
		return (sl->vpos + 1) & 0xff;
	return sl != c->slices ? 0x0b : second ? 0x0c : 0x0d;
}

/* the slices, a start code in front where the client left it out */
static void put_slices(struct ctx *c, int second)
{
	unsigned int i;

	for (i = 0; i < c->nslices; i++) {
		const struct slice *sl = &c->slices[i];
		const uint8_t *d = c->data.p + sl->off;

		if (slice_starts(sl) && !start_code_len(d, sl->size)) {
			uint8_t sc[4] = { 0, 0, 1, start_code(c, sl, second) };

			bytes_put(&c->au, sc, c->codec == SPURS_VDEC_H264 ? 3 : 4);
		}
		bytes_put(&c->au, d, sl->size);
	}
}

static int put_changed(struct bytes *au, struct bytes *last, const struct bytes *now, int force)
{
	if (!force && bytes_equal(now, last))
		return 0;
	bytes_put(au, now->p, now->n);
	bytes_copy(last, now);
	if (last->err)
		au->err = 1;
	return 1;
}

static VAStatus build_h264(struct ctx *c, struct picinfo *pi)
{
	static const uint8_t aud[] = { 0, 0, 0, 1, 9, 0xf0 };
	const VAPictureParameterBufferH264 *p = &c->pic.h264;
	unsigned int i, n, pps_id = 0, idr = 0, key = 1, first = 1;
	int force_pps;
	int32_t poc;

	if (p->seq_fields.bits.chroma_format_idc != 1 || p->bit_depth_luma_minus8 || p->bit_depth_chroma_minus8)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	for (i = 0; i < c->nslices; i++) {
		const struct slice *sl = &c->slices[i];
		const uint8_t *d = c->data.p + sl->off;
		size_t sc = start_code_len(d, sl->size);
		struct h264_slice_header sh;

		if (!slice_starts(sl))
			continue;
		if (h264_parse_slice(d + sc, sl->size - sc, p, &sh))
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		if (first) {
			pps_id = sh.pps_id;
			idr = sh.nal_type == 5;
			first = 0;
		}
		if (sh.slice_type != 2 && sh.slice_type != 4) {
			key = 0;
			/* a slice not overriding them uses the PPS defaults */
			if (!sh.override) {
				c->l0_default = sl->l0;
				if (sh.slice_type == 1)
					c->l1_default = sl->l1;
			}
		}
	}
	if (first)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	pi->idr = idr;
	pi->field = p->pic_fields.bits.field_pic_flag;
	pi->bottom = !!(p->CurrPic.flags & VA_PICTURE_H264_BOTTOM_FIELD);
	pi->second = pi->field && c->last_field && c->last_surface == c->target && c->last_bottom != pi->bottom;
	if (pi->second) {
		pi->skip = c->last_skipped;
		if (pi->skip)
			return VA_STATUS_SUCCESS;
	} else {
		poc = !pi->field ? (p->CurrPic.TopFieldOrderCnt < p->CurrPic.BottomFieldOrderCnt ?
				    p->CurrPic.TopFieldOrderCnt : p->CurrPic.BottomFieldOrderCnt) :
		      pi->bottom ? p->CurrPic.BottomFieldOrderCnt : p->CurrPic.TopFieldOrderCnt;
		/* (re)start at an I picture, without the pictures before it in output order */
		if (c->need_key) {
			if (!key) {
				pi->skip = 1;
				return VA_STATUS_SUCCESS;
			}
			c->need_key = 0;
			c->leading = !idr;
			c->key_poc = poc;
		} else if (c->leading) {
			if (!idr && poc < c->key_poc) {
				pi->skip = 1;
				return VA_STATUS_SUCCESS;
			}
			if (idr || p->pic_fields.bits.reference_pic_flag)
				c->leading = 0;
		}
		/* the pictures before an IDR picture are still needed while the sequence is the same */
		if (key) {
			c->tmp.n = 0;
			c->tmp.err = 0;
			h264_put_sps(&c->tmp, p, c->profile_idc, c->reorder);
			start_history(c, idr && !bytes_equal(&c->tmp, &c->sps));
		}

		/* the reorder depth seen: earlier pictures following in output order */
		if (idr)
			c->npocs = c->poc_next = 0;
		for (i = n = 0; i < c->npocs; i++)
			n += c->pocs[i] > poc;
		/* more than the DPB holds: the POC was reset */
		if (n > h264_dpb_frames(p)) {
			c->npocs = c->poc_next = 0;
			n = 0;
		}
		if (n > c->reorder_seen)
			c->reorder_seen = n;
		c->pocs[c->poc_next] = poc;
		c->poc_next = (c->poc_next + 1) % (H264_MAX_DPB + 1);
		if (c->npocs <= H264_MAX_DPB)
			c->npocs++;
	}

	if (h264_needs_high(p, &c->iq))
		c->profile_idc = 100;
	if (p->seq_fields.bits.pic_order_cnt_type == 1 && !c->warned) {
		fprintf(stderr, "spurs_drv_video: POC type 1: VA-API passes no offsets, decoding fails\n");
		c->warned = 1;
	}
	/* a new reorder depth with a new sequence, for the decoder */
	if (idr || c->need_headers)
		c->reorder = c->reorder_seen;
	bytes_put(&c->au, aud, sizeof(aud));
	c->tmp.n = 0;
	c->tmp.err = 0;
	h264_put_sps(&c->tmp, p, c->profile_idc, c->reorder);
	force_pps = c->need_headers || !bytes_equal(&c->tmp, &c->sps);
	c->sps_off = c->au.n;
	if (put_changed(&c->au, &c->sps, &c->tmp, c->need_headers)) {
		c->sps_len = c->au.n - c->sps_off;
		c->sps_pic = *p;
	}
	c->tmp.n = 0;
	h264_put_pps(&c->tmp, p, &c->iq, pps_id, c->l0_default, c->l1_default);
	put_changed(&c->au, &c->pps, &c->tmp, force_pps);
	c->need_headers = 0;
	put_slices(c, pi->second);
	return c->au.err || c->tmp.err ? VA_STATUS_ERROR_ALLOCATION_FAILED : VA_STATUS_SUCCESS;
}

static VAStatus build_mpeg2(struct ctx *c, struct picinfo *pi)
{
	const VAPictureParameterBufferMPEG2 *p = &c->pic.mpeg2;
	const unsigned int type = p->picture_coding_type, structure = p->picture_coding_extension.bits.picture_structure;
	const int anchor = type == 1 || type == 2;

	if (type < 1 || type > 3 || structure < 1)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	pi->field = structure != 3;
	pi->bottom = structure == 2;
	pi->second = pi->field && !p->picture_coding_extension.bits.is_first_field && c->last_field &&
		     c->last_surface == c->target;
	if (pi->second) {
		pi->skip = c->last_skipped;
		if (pi->skip)
			return VA_STATUS_SUCCESS;
	} else {
		/* (re)start at an I picture, without the B pictures referring to the one before */
		if (c->need_key) {
			if (type != 1) {
				pi->skip = 1;
				return VA_STATUS_SUCCESS;
			}
			c->need_key = 0;
			c->leading = 1;
			c->tr_anchor = c->nb = 0;
		} else if (c->leading) {
			if (!anchor) {
				pi->skip = 1;
				return VA_STATUS_SUCCESS;
			}
			c->leading = 0;
		}
		/* temporal_reference in display order, the B pictures of the last interval assumed again */
		if (anchor) {
			unsigned int nb = c->nb;

			c->tr_prev = c->tr_anchor;
			c->tr_anchor = c->tr_prev + nb + 1;
			c->tr_last = c->tr_anchor;
			c->nb = 0;
		} else {
			c->tr_last = c->tr_prev + ++c->nb;
		}
		if (type == 1)
			start_history(c, 0);
	}

	if (c->need_headers || p->horizontal_size != c->seq_width || p->vertical_size != c->seq_height) {
		mpeg2_put_sequence(&c->au, p->horizontal_size, p->vertical_size);
		c->seq_width = p->horizontal_size;
		c->seq_height = p->vertical_size;
		memcpy(c->dec_intra, mpeg2_default_intra, 64);
		memcpy(c->dec_non_intra, mpeg2_default_non_intra, 64);
		c->need_headers = 0;
	}
	mpeg2_put_picture(&c->au, p, c->tr_last);
	if (memcmp(c->intra, c->dec_intra, 64) || memcmp(c->non_intra, c->dec_non_intra, 64)) {
		mpeg2_put_quant(&c->au, c->intra, c->non_intra);
		memcpy(c->dec_intra, c->intra, 64);
		memcpy(c->dec_non_intra, c->non_intra, 64);
	}
	put_slices(c, pi->second);
	{
		/*
		 * The decoder ends a picture only at the next start code, so a picture synced before the next
		 * is fed would stall: a user_data start code ends it now (skipped, decoder warning 0x4).
		 */
		static const uint8_t ud[4] = { 0, 0, 1, 0xb2 };

		bytes_put(&c->au, ud, sizeof(ud));
	}
	return c->au.err ? VA_STATUS_ERROR_ALLOCATION_FAILED : VA_STATUS_SUCCESS;
}

static VAStatus build_vc1(struct ctx *c, struct picinfo *pi)
{
	const VAPictureParameterBufferVC1 *p = &c->pic.vc1;
	const unsigned int type = p->picture_fields.bits.picture_type;
	int key, b;

	pi->field = p->picture_fields.bits.frame_coding_mode == 2;
	pi->second = pi->field && !p->picture_fields.bits.is_first_field && c->last_field &&
		     c->last_surface == c->target;
	/* frames: I, P, B, BI, skipped; fields: I/I, I/P, P/I, P/P, B/B, B/BI, BI/B, BI/BI */
	key = pi->field ? type < 2 : !type;
	b = pi->field ? type > 3 : type == 2 || type == 3;
	if (pi->second) {
		pi->skip = c->last_skipped;
		if (pi->skip)
			return VA_STATUS_SUCCESS;
	} else {
		/* (re)start at an I picture, without the B pictures referring to the one before */
		if (c->need_key) {
			if (!key) {
				pi->skip = 1;
				return VA_STATUS_SUCCESS;
			}
			c->need_key = 0;
			c->leading = 1;
		} else if (c->leading) {
			if (b) {
				pi->skip = 1;
				return VA_STATUS_SUCCESS;
			}
			c->leading = 0;
		}
		if (key)
			start_history(c, 0);
		/*
		 * VA-API passes POSTPROC but not POSTPROCFLAG, which says whether the picture
		 * headers have it: set from the first picture on with a value.
		 */
		if (p->post_processing)
			c->postprocflag = 1;
		c->tmp.n = 0;
		c->tmp.err = 0;
		vc1_put_headers(&c->tmp, p, c->postprocflag);
		/* in front of I pictures: repeated elsewhere, the next B picture decodes with errors */
		put_changed(&c->au, &c->sps, &c->tmp, c->need_headers && key);
		if (key)
			c->need_headers = 0;
	}
	put_slices(c, pi->second);
	return c->au.err || c->tmp.err ? VA_STATUS_ERROR_ALLOCATION_FAILED : VA_STATUS_SUCCESS;
}

/* the access unit of the picture assembled, its tag; drv lock held */
static VAStatus build(struct ctx *c, struct picinfo *pi, uint64_t *tag)
{
	struct surface *s = heap_get(&c->drv->surfaces, c->target);
	unsigned int i;
	VAStatus st;

	if (!s)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (!c->have_pic || !c->nslices)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (c->error)
		return VA_STATUS_ERROR_DECODING_ERROR;
	if (c->last_data != c->data.n)
		bind_slices(c, c->last_data);
	for (i = 0; i < c->nslices; i++)
		if (!c->slices[i].bound || c->slices[i].off > c->data.n ||
		    c->slices[i].size > c->data.n - c->slices[i].off)
			return VA_STATUS_ERROR_INVALID_BUFFER;
	c->au.n = 0;
	c->au.err = 0;
	c->sps_len = 0;
	st = c->codec == SPURS_VDEC_H264 ? build_h264(c, pi) :
	     c->codec == SPURS_VDEC_VC1 ? build_vc1(c, pi) : build_mpeg2(c, pi);
	if (st)
		return st;
	if (pi->second) {
		*tag = c->last_tag;
	} else {
		*tag = c->next_tag;
		c->next_tag = (c->next_tag + 1) & TAG_MASK;
		st = retarget(c, s, c->target, *tag, pi->skip);
	}
	c->last_surface = c->target;
	c->last_field = pi->field;
	c->last_bottom = pi->bottom;
	c->last_skipped = pi->skip;
	c->last_tag = *tag;
	return st;
}

static int history_tag(const struct ctx *c, uint64_t tag)
{
	unsigned int i;

	for (i = 0; i < c->naus; i++)
		if (c->aus[i].tag == tag)
			return 1;
	return 0;
}

static int pending_tag(const struct ctx *c, uint64_t tag)
{
	unsigned int i;

	for (i = 0; i < c->npend; i++)
		if (c->pend[i].tag == tag)
			return 1;
	return 0;
}

/*
 * feed_lock and drv lock held, dropped while feeding: the history again,
 * from discard on tags for the pictures nobody waits for any more
 */
static int replay(struct ctx *c, uint64_t discard)
{
	struct drv *drv = c->drv;
	unsigned int i;
	int ret = 0;

	for (i = 0; !ret && i < c->naus; i++) {
		const struct au *a = &c->aus[i];
		const uint8_t *p = c->history.p + a->off;
		uint64_t tag = pending_tag(c, a->tag) ? a->tag : (discard + i) & TAG_MASK;
		size_t size = a->size;

		/* the SPS with the reorder depth known now */
		if (a->sps_len) {
			c->tmp.n = 0;
			c->tmp.err = 0;
			bytes_put(&c->tmp, p, a->sps_off);
			h264_put_sps(&c->tmp, &c->sps_pic, c->profile_idc, c->reorder);
			bytes_put(&c->tmp, p + a->sps_off + a->sps_len, size - a->sps_off - a->sps_len);
			if (c->tmp.err)
				return -ENOMEM;
			p = c->tmp.p;
			size = c->tmp.n;
		}
		pthread_mutex_unlock(&drv->lock);
		ret = spurs_vdec_feed(c->vd, p, size, tag, 1);
		pthread_mutex_lock(&drv->lock);
	}
	c->replay = 0;
	return ret;
}

/* feed_lock and drv lock held, dropped while feeding: the access unit built, into the history too */
static int feed_au(struct ctx *c, uint64_t tag)
{
	struct drv *drv = c->drv;
	int ret;

	pthread_mutex_unlock(&drv->lock);
	ret = spurs_vdec_feed(c->vd, c->au.p, c->au.n, tag, 1);
	pthread_mutex_lock(&drv->lock);
	if (!ret)
		add_history(c, tag);
	c->pushed_out = 0;
	return ret;
}

/*
 * VC-1: a first field waits for the second one, which joins it; one that stays
 * alone is dropped. 1: nothing to feed yet, negative: error.
 */
static int join_fields(struct ctx *c, const struct picinfo *pi, uint64_t tag)
{
	if (c->codec != SPURS_VDEC_VC1)
		return 0;
	if (pi->second && c->first.n) {
		bytes_put(&c->first, c->au.p, c->au.n);
		bytes_copy(&c->au, &c->first);
	} else if (c->first.n) {
		fprintf(stderr, "spurs_drv_video: VC-1 field without the second one dropped\n");
		pend_remove(c, c->first_tag);
		picture_done(c->drv, c->first_surface, c->first_tag, c->id, 1);
	}
	c->first.n = 0;
	if (pi->field && !pi->second) {
		bytes_copy(&c->first, &c->au);
		c->first_tag = tag;
		c->first_surface = c->target;
	}
	return c->first.err || c->au.err ? -ENOMEM : c->first.n ? 1 : 0;
}

VAStatus ctx_end(struct ctx *c)
{
	struct drv *drv = c->drv;
	struct picinfo pi = { 0 };
	uint64_t tag = 0, discard;
	VAStatus st;

	c->refs++;
	pthread_mutex_unlock(&drv->lock);
	pthread_mutex_lock(&c->feed_lock);
	pthread_mutex_lock(&drv->lock);
	/* the pictures fed again get tags no surface waits for, older than the picture's */
	discard = c->next_tag;
	if (c->replay)
		c->next_tag = (c->next_tag + c->naus) & TAG_MASK;
	st = build(c, &pi, &tag);
	if (st == VA_STATUS_SUCCESS && !pi.skip) {
		int ret = 0;

		/* an I picture still needs them (open GOP), an IDR picture not */
		if (c->replay && !pi.idr)
			ret = replay(c, discard);
		c->replay = 0;
		if (!ret)
			ret = join_fields(c, &pi, tag);
		if (!ret)
			ret = feed_au(c, tag);
		if (ret < 0) {
			fprintf(stderr, "spurs_drv_video: feeding the decoder failed: %s\n", spurs_strerror(ret));
			pend_remove(c, tag);
			picture_done(drv, c->target, tag, c->id, 1);
			st = VA_STATUS_ERROR_DECODING_ERROR;
		}
		c->progress = now_ms();
	}
	c->target = VA_INVALID_ID;
	c->have_pic = 0;
	c->nslices = 0;
	c->data.n = 0;
	c->refs--;
	pthread_cond_broadcast(&drv->cond);
	pthread_mutex_unlock(&c->feed_lock);
	return st;
}

/* feed_lock and drv lock held: the decoder outputs everything held and ends the stream */
static int end_stream(struct ctx *c)
{
	struct drv *drv = c->drv;
	uint64_t ends = c->ends, end;
	int ret;

	pthread_mutex_unlock(&drv->lock);
	ret = spurs_vdec_flush(c->vd);
	pthread_mutex_lock(&drv->lock);
	end = now_ms() + FLUSH_MS;
	while (!ret && c->ends == ends && !c->error && now_ms() < end)
		drv_wait(drv, end - now_ms());
	if (ret || c->ends == ends) {
		fprintf(stderr, "spurs_drv_video: the decoder did not end the stream: %s\n",
			ret ? spurs_strerror(ret) : "timeout");
		return ret ? ret : -ETIMEDOUT;
	}
	return 0;
}

/*
 * drv lock held: the decoder outputs everything held; pictures it dropped
 * are decoded again with the reorder depth known now, the rest is lost
 */
static void ctx_flush(struct ctx *c, uint64_t progress)
{
	struct drv *drv = c->drv;

	c->refs++;
	pthread_mutex_unlock(&drv->lock);
	pthread_mutex_lock(&c->feed_lock);
	pthread_mutex_lock(&drv->lock);
	if (c->progress == progress && !c->error && !c->quit) {
		unsigned int i;
		int ret = end_stream(c);

		for (i = 0; !ret && c->history_ok && i < c->npend; i++)
			if (history_tag(c, c->pend[i].tag))
				break;
		if (!ret && c->history_ok && i < c->npend) {
			uint64_t discard = c->next_tag;

			c->next_tag = (c->next_tag + c->naus) & TAG_MASK;
			c->reorder = c->reorder_seen;
			ret = replay(c, discard);
			if (!ret)
				end_stream(c);
		}
		fail_pending(c);
		c->need_headers = 1;
		if (c->history_ok && c->naus) {
			c->replay = 1;
		} else {
			c->need_key = 1;
			c->leading = 0;
			c->last_field = 0;
		}
		c->progress = now_ms();
	}
	c->refs--;
	pthread_cond_broadcast(&drv->cond);
	pthread_mutex_unlock(&c->feed_lock);
}

/* drv lock held: VC-1, fillers behind the access units, which keeps the decoder's references */
static void push_out(struct ctx *c, uint64_t progress)
{
	struct drv *drv = c->drv;
	int ret;

	c->refs++;
	pthread_mutex_unlock(&drv->lock);
	pthread_mutex_lock(&c->feed_lock);
	pthread_mutex_lock(&drv->lock);
	if (c->progress == progress && !c->pushed_out && !c->error && !c->quit) {
		c->pushed_out = 1;
		pthread_mutex_unlock(&drv->lock);
		ret = spurs_vdec_push_out(c->vd, VC1_LAG);
		pthread_mutex_lock(&drv->lock);
		if (!ret)
			c->progress = now_ms();
	}
	c->refs--;
	pthread_cond_broadcast(&drv->cond);
	pthread_mutex_unlock(&c->feed_lock);
}

/* drv lock held: the surface's context, flushed when it stalls */
static struct ctx *check_stall(struct drv *drv, struct surface *s)
{
	struct ctx *c = heap_get(&drv->contexts, s->ctx);
	uint64_t now = now_ms(), since;

	if (!c) {
		s->pending = 0;
		s->lost = 1;
		return NULL;
	}
	if (!s->wait_since)
		s->wait_since = now;
	since = c->progress > s->wait_since ? c->progress : s->wait_since;
	if (c->codec == SPURS_VDEC_VC1 && !c->pushed_out && now - since >= PUSH_OUT_MS)
		push_out(c, c->progress);
	else
	if (now - since >= STALL_MS)
		ctx_flush(c, c->progress);
	return c;
}

VAStatus surface_wait(struct drv *drv, VASurfaceID id, uint64_t timeout_ns)
{
	const uint64_t start = now_ms();
	const uint64_t limit = timeout_ns == VA_TIMEOUT_INFINITE ? UINT64_MAX : start + timeout_ns / 1000000;

	for (;;) {
		struct surface *s = heap_get(&drv->surfaces, id);
		uint64_t now;

		if (!s)
			return VA_STATUS_ERROR_INVALID_SURFACE;
		if (!s->pending)
			return VA_STATUS_SUCCESS;
		if (!check_stall(drv, s))
			return VA_STATUS_SUCCESS;
		s = heap_get(&drv->surfaces, id);
		if (!s || !s->pending)
			continue;
		now = now_ms();
		if (now >= limit)
			return VA_STATUS_ERROR_TIMEDOUT;
		drv_wait(drv, limit - now < PUSH_OUT_MS / 2 ? limit - now : PUSH_OUT_MS / 2);
	}
}

VAStatus surface_status(struct drv *drv, VASurfaceID id, VASurfaceStatus *status)
{
	struct surface *s = heap_get(&drv->surfaces, id);

	if (!s)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (s->pending)
		check_stall(drv, s);
	s = heap_get(&drv->surfaces, id);
	if (!s)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	*status = s->pending ? VASurfaceRendering : VASurfaceReady;
	return VA_STATUS_SUCCESS;
}
