// SPDX-License-Identifier: GPL-2.0
/*
 * libspurs video decoding: host side of the vdec.elf protocol.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "spurs_vdec.h"
#include "spurs_vdec_proto.h"
#include "vc1.h"

/* the SPU control program, linked in by vdec_elf.S */
extern const uint8_t spurs_vdec_elf[], spurs_vdec_elf_end[];

#define PES_HEADER	32
#define READY_TIMEOUT	5000
#define SEND_RETRIES	10000	/* 1 ms apart */

struct spurs_vdec {
	struct spurs *s;
	int codec;
	struct spurs_program prog;
	uint32_t thread, cmd_q, evt_q;
	uint32_t warned;	/* decoder warning codes reported */
	uint32_t max_w, max_h;		/* largest picture: service and slot size */
	uint32_t in_mem, in_ea, in_size, out_mem, out_ea, slot_size, nslots;

	pthread_t rx;
	int rx_started;
	pthread_mutex_t lock;		/* what the receiver updates */
	pthread_cond_t cond;
	pthread_mutex_t feed_lock;	/* feeders, not held by the receiver: the command queue can drain */

	/* input ring: totals mod 2^32, host offset, the partial last block */
	uint32_t written, consumed, in_off;
	uint8_t tail[VDEC_ALIGN];
	uint8_t *stage;
	size_t stage_size;

	/* VC-1: the SPU program keeps the ends of as many access units */
	uint32_t unit_end[VDEC_MAX_UNITS];
	unsigned int unit_r, unit_w;
	struct vc1 vc1;

	/* decoded pictures not yet taken */
	struct spurs_vdec_picture *pics;
	unsigned int npics, pics_alloc;
	uint32_t filler_slots;		/* their pictures are given back by spurs_vdec_get_picture */
	int ready, ends, error, quit;
	uint64_t version;

	uint8_t *rbuf;
};

/* a full command queue (status 9) drains as the SPU program runs */
static int send_cmd(struct spurs_vdec *d, uint32_t code, uint32_t a1, uint32_t a2)
{
	const struct timespec pause = { 0, 1000000 };
	uint8_t m[VDEC_CMD_SIZE] = { 0 };
	unsigned int tries = 0;
	int ret;

	spurs_put_be32(m, code);
	spurs_put_be32(m + 4, a1);
	spurs_put_be32(m + 8, a2);
	while ((ret = spurs_queue_send(d->s, d->cmd_q, m, sizeof(m))) == SP3_RC_OPERATION_FAILED &&
	       ++tries < SEND_RETRIES)
		nanosleep(&pause, NULL);
	return ret;
}

static uint32_t si(const uint8_t *s, unsigned int off)
{
	return spurs_be32(s + off);
}

static uint32_t si_crop(const uint8_t *s, unsigned int off)
{
	uint32_t v = si(s, off);

	return v == VDEC_SI_NONE ? 0 : v;
}

static void picture_event(struct spurs_vdec *d, const uint8_t *m)
{
	struct spurs_vdec_picture *p;
	const uint8_t *s = m + VDEC_EVT_HDR;
	uint32_t hi;

	if (d->npics == d->pics_alloc) {
		unsigned int n = d->pics_alloc ? 2 * d->pics_alloc : 8;
		void *np = realloc(d->pics, n * sizeof(*d->pics));

		if (!np) {
			d->error = -ENOMEM;
			return;
		}
		d->pics = np;
		d->pics_alloc = n;
	}
	p = &d->pics[d->npics++];
	memset(p, 0, sizeof(*p));
	p->slot = spurs_be32(m + 4);
	p->pitch = spurs_be32(m + 8);
	p->uv_offset = spurs_be32(m + 12);
	p->width = spurs_be32(m + 16);
	p->height = spurs_be32(m + 20);
	memcpy(p->sideinfo, s, sizeof(p->sideinfo));
	if (d->codec != SPURS_VDEC_MPEG2) {
		p->crop_left = si_crop(s, VDEC_SI_CROP_LEFT);
		p->crop_top = si_crop(s, VDEC_SI_CROP_TOP);
	}
	hi = si(s, VDEC_SI_PTS_HI);
	p->has_pts = hi != VDEC_SI_NONE;
	p->pts = (uint64_t)(hi & 1) << 32 | si(s, VDEC_SI_PTS_LO);
	if (d->codec == SPURS_VDEC_VC1) {	/* no PTS in the side info */
		struct vc1_stamp t = vc1_pop(&d->vc1, si(s, VDEC_SI_TYPE) >= VDEC_SI_TYPE_B ? VC1_B : VC1_REF);

		if (t.filler) {
			d->filler_slots |= p->slot < 32 ? 1u << p->slot : 0;
			d->npics--;
			return;
		}
		p->has_pts = t.has_pts;
		p->pts = t.pts;
	}
	p->progressive = si(s, VDEC_SI_PROGRESSIVE) == 1;
	p->top_field_first = si(s, VDEC_SI_TFF) == 1;
	p->frame_lost = si(s, VDEC_SI_FRAME_LOST) == 1;
}

/* receiver: everything the SPU program reports */
static void *rx_thread(void *arg)
{
	struct spurs_vdec *d = arg;
	uint8_t m[VDEC_EVT_SIZE];

	for (;;) {
		uint32_t len = sizeof(m);
		int ret = spurs_queue_recv(d->s, d->evt_q, SP3_TIMEOUT_INFINITE, m, &len);

		pthread_mutex_lock(&d->lock);
		if (d->quit) {
			pthread_mutex_unlock(&d->lock);
			break;
		}
		if (ret || len < 16) {
			d->error = ret < 0 ? ret : -EIO;
			pthread_cond_broadcast(&d->cond);
			pthread_mutex_unlock(&d->lock);
			break;
		}
		switch (spurs_be32(m)) {
		case VDEC_EVT_READY:
			d->ready = 1;
			break;
		case VDEC_EVT_CONSUMED:
			d->consumed = spurs_be32(m + 4);
			while (d->unit_r != d->unit_w &&
			       (int32_t)(d->consumed - d->unit_end[d->unit_r % VDEC_MAX_UNITS]) >= 0)
				d->unit_r++;
			break;
		case VDEC_EVT_PICTURE:
			if (len >= VDEC_EVT_SIZE)
				picture_event(d, m);
			break;
		case VDEC_EVT_END:
			d->ends++;
			break;
		case VDEC_EVT_STATUS:
			/* each warning code once per decoder */
			if (spurs_be32(m + 4) == 2 && !(d->warned & spurs_be32(m + 8))) {
				d->warned |= spurs_be32(m + 8);
				fprintf(stderr, "libspurs: decoder warning %#x\n", spurs_be32(m + 8));
			}
			break;
		case VDEC_EVT_VERSION:
			d->version = (uint64_t)spurs_be32(m + 4) << 32 | spurs_be32(m + 8);
			break;
		case VDEC_EVT_ERROR:
			fprintf(stderr, "libspurs: decoder program error %u (%#x)\n", spurs_be32(m + 4),
				spurs_be32(m + 8));
			d->error = -EIO;
			break;
		}
		pthread_cond_broadcast(&d->cond);
		pthread_mutex_unlock(&d->lock);
	}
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
static int wait_cond(struct spurs_vdec *d, const struct timespec *ts)
{
	if (!ts)
		return pthread_cond_wait(&d->cond, &d->lock) ? -EIO : 0;
	return pthread_cond_timedwait(&d->cond, &d->lock, ts) == ETIMEDOUT ? -ETIMEDOUT : 0;
}

static void release_objects(struct spurs_vdec *d)
{
	if (d->out_ea)
		spurs_mem_unmap(d->s, d->out_ea);
	if (d->out_mem)
		spurs_object_delete(d->s, d->out_mem);
	if (d->in_ea)
		spurs_mem_unmap(d->s, d->in_ea);
	if (d->in_mem)
		spurs_object_delete(d->s, d->in_mem);
	if (d->cmd_q)
		spurs_object_delete(d->s, d->cmd_q);
	if (d->evt_q)
		spurs_object_delete(d->s, d->evt_q);
	if (d->prog.mem)
		spurs_program_unload(d->s, &d->prog);
}

static void vdec_free(struct spurs_vdec *d)
{
	pthread_mutex_destroy(&d->lock);
	pthread_mutex_destroy(&d->feed_lock);
	pthread_cond_destroy(&d->cond);
	free(d->vc1.q);
	free(d->pics);
	free(d->stage);
	free(d->rbuf);
	free(d);
}

static int create_objects(struct spurs_vdec *d)
{
	struct spurs *s = d->s;
	int ret;

	ret = spurs_queue_create(s, SP3_HOST(SP3_W | SP3_X) | SP3_SPE(SP3_R), 16, VDEC_CMD_SIZE, &d->cmd_q);
	if (!ret)	/* the host also writes it, to wake its receiver */
		ret = spurs_queue_create(s, SP3_HOST(SP3_R | SP3_W | SP3_X) | SP3_SPE(SP3_W), 16,
					 VDEC_EVT_SIZE, &d->evt_q);
	if (!ret)
		ret = spurs_mem_create(s, SP3_HOST(SP3_W | SP3_X) | SP3_SPE_MAPPED(SP3_R), d->in_size, 0,
				       &d->in_mem);
	if (!ret)
		ret = spurs_mem_map(s, d->in_mem, 0, d->in_size, SP3_MAP_READ, &d->in_ea);
	if (!ret)
		ret = spurs_mem_create(s, SP3_HOST(SP3_R | SP3_X) | SP3_SPE_MAPPED(SP3_R | SP3_W),
				       d->slot_size * d->nslots, 0, &d->out_mem);
	if (!ret)
		ret = spurs_mem_map(s, d->out_mem, 0, d->slot_size * d->nslots,
				    SP3_MAP_READ | SP3_MAP_WRITE, &d->out_ea);
	if (!ret)
		ret = spurs_program_load(s, spurs_vdec_elf, spurs_vdec_elf_end - spurs_vdec_elf, &d->prog);
	return ret;
}

int spurs_vdec_open(struct spurs *s, const struct spurs_vdec_config *cfg, struct spurs_vdec **out)
{
	struct spurs_vdec *d;
	struct timespec ts;
	uint32_t args[VDEC_ARG_WORDS] = { 0 };
	int ret;

	if (cfg->codec != SPURS_VDEC_MPEG2 && cfg->codec != SPURS_VDEC_H264 && cfg->codec != SPURS_VDEC_VC1)
		return -EINVAL;
	ret = spurs_connect_once(s);
	if (ret)
		return ret;
	ret = spurs_reserve(s, 0, 1000, 1,
			    cfg->codec == SPURS_VDEC_MPEG2 ? SP3_RESOURCE_VDEC : SP3_RESOURCE_VIP);
	if (ret == SP3_RC_TIMED_OUT)	/* another session holds the decoder */
		return -EBUSY;
	if (ret && ret != 5)		/* 5: this session holds a reservation already */
		return ret;

	d = calloc(1, sizeof(*d));
	if (!d)
		return -ENOMEM;
	d->s = s;
	d->codec = cfg->codec;
	d->in_size = cfg->input_size ? (cfg->input_size + VDEC_ALIGN - 1) & ~(VDEC_ALIGN - 1) : 4 << 20;
	d->nslots = cfg->slots ? cfg->slots : 4;
	d->max_w = cfg->max_width && cfg->max_width < 1920 ? (cfg->max_width + 15) & ~15u : 1920;
	d->max_h = cfg->max_height && cfg->max_height < 1088 ? (cfg->max_height + 15) & ~15u : 1088;
	/* NV12 with the program's pitch (128-byte rows) */
	d->slot_size = (d->max_w + VDEC_ALIGN - 1) / VDEC_ALIGN * VDEC_ALIGN * d->max_h * 3 / 2;
	d->slot_size = (d->slot_size + VDEC_ALIGN - 1) & ~(VDEC_ALIGN - 1);
	pthread_mutex_init(&d->lock, NULL);
	pthread_mutex_init(&d->feed_lock, NULL);
	{
		pthread_condattr_t ca;

		pthread_condattr_init(&ca);
		pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
		pthread_cond_init(&d->cond, &ca);
		pthread_condattr_destroy(&ca);
	}
	if (d->in_size < 1 << 16 || d->nslots > 32 || posix_memalign((void **)&d->rbuf, 4096, d->slot_size)) {
		vdec_free(d);
		return -EINVAL;
	}

	ret = create_objects(d);
	if (ret)
		goto err;
	ret = pthread_create(&d->rx, NULL, rx_thread, d) ? -EAGAIN : 0;
	if (ret)
		goto err;
	d->rx_started = 1;

	args[0] = d->codec;
	args[1] = d->cmd_q;
	args[2] = d->evt_q;
	args[3] = cfg->start_any_i ? 1 : 0;
	args[4] = d->in_ea;
	args[5] = d->in_size;
	args[6] = d->out_ea;
	args[7] = d->slot_size;
	args[8] = d->nslots;
	/*
	 * The VC-1 service takes the same memory for every size and decodes nothing when
	 * created for 720 x 576 or less: always the size of the vendor programs.
	 */
	args[9] = d->codec == SPURS_VDEC_VC1 ? 1920 : d->max_w;
	args[10] = d->codec == SPURS_VDEC_VC1 ? 1088 : d->max_h;
	ret = spurs_program_run(s, &d->prog, args, VDEC_ARG_WORDS, &d->thread);
	if (ret)
		goto err;

	deadline(&ts, READY_TIMEOUT);
	pthread_mutex_lock(&d->lock);
	while (!d->ready && !d->error && !ret)
		ret = wait_cond(d, &ts);
	if (!ret)
		ret = d->error;
	pthread_mutex_unlock(&d->lock);
	if (ret)
		goto err;
	*out = d;
	return 0;

err:
	spurs_vdec_close(d);
	return ret;
}

void spurs_vdec_close(struct spurs_vdec *d)
{
	struct spurs_stop stop;

	if (!d)
		return;
	if (d->thread) {
		if (send_cmd(d, VDEC_CMD_QUIT, 0, 0) || spurs_thread_wait(d->s, d->thread, &stop))
			fprintf(stderr, "libspurs: decoder program did not stop\n");
		spurs_thread_delete(d->s, d->thread);
	}
	if (d->rx_started) {
		uint8_t wake[16] = { 0 };

		pthread_mutex_lock(&d->lock);
		d->quit = 1;
		pthread_mutex_unlock(&d->lock);
		spurs_queue_send(d->s, d->evt_q, wake, sizeof(wake));
		pthread_join(d->rx, NULL);
	}
	release_objects(d);
	vdec_free(d);
}

static void pes_header(uint8_t *h, int codec, uint64_t pts, int has_pts)
{
	memset(h, 0xff, PES_HEADER);
	h[0] = 0;
	h[1] = 0;
	h[2] = 1;
	h[3] = codec == SPURS_VDEC_VC1 ? 0xfd : 0xe0;
	h[4] = 0;
	h[5] = 0;
	h[6] = 0x85;
	h[7] = has_pts ? 0x80 : 0;
	/* H.264: the last header byte is a zero, the first start code has four bytes */
	h[8] = codec == SPURS_VDEC_H264 ? 0x16 : 0x17;
	if (has_pts) {
		h[9] = 0x21 | ((pts >> 29) & 0x0e);
		h[10] = pts >> 22;
		h[11] = ((pts >> 14) & 0xfe) | 1;
		h[12] = pts >> 7;
		h[13] = ((pts << 1) & 0xfe) | 1;
	}
	if (codec == SPURS_VDEC_H264)
		h[31] = 0;
}

/* feed_lock held: copy into the ring from the block holding in_off */
static int ring_write(struct spurs_vdec *d, size_t n)
{
	uint32_t block = d->in_off & ~(VDEC_ALIGN - 1), head = d->in_off - block;
	size_t total = head + n, first = d->in_size - block;
	int ret;

	if (first > total)
		first = total;
	ret = spurs_write(d->s, d->in_mem, block, d->stage, first);
	if (!ret && total > first)
		ret = spurs_write(d->s, d->in_mem, 0, d->stage + first, total - first);
	if (ret)
		return ret;
	d->in_off = (d->in_off + n) % d->in_size;
	head = d->in_off & (VDEC_ALIGN - 1);
	memcpy(d->tail, d->stage + total - head, head);
	return 0;
}

/* feed_lock held: one PES packet into the ring, announced with eos */
static int feed_locked(struct spurs_vdec *d, const void *data, size_t size, uint64_t pts, int has_pts, int eos)
{
	size_t n = PES_HEADER + size, head, need;
	int ret = 0;

	/* keep one block free, so the ring never looks empty when full */
	if (n + VDEC_ALIGN > d->in_size)
		return -E2BIG;
	pthread_mutex_lock(&d->lock);
	while (!d->error && !ret &&
	       (n + VDEC_ALIGN > d->in_size - (d->written - d->consumed) ||
		(d->codec == SPURS_VDEC_VC1 && d->unit_w - d->unit_r >= VDEC_MAX_UNITS - 1)))
		ret = wait_cond(d, NULL);
	if (!ret)
		ret = d->error;
	if (!ret && d->codec == SPURS_VDEC_VC1)
		d->unit_end[d->unit_w++ % VDEC_MAX_UNITS] = d->written + n;
	pthread_mutex_unlock(&d->lock);
	if (ret)
		return ret;

	head = d->in_off & (VDEC_ALIGN - 1);
	need = head + n;
	if (need > d->stage_size) {
		uint8_t *p = realloc(d->stage, need);

		if (!p)
			return -ENOMEM;
		d->stage = p;
		d->stage_size = need;
	}
	memcpy(d->stage, d->tail, head);
	pes_header(d->stage + head, d->codec, pts, has_pts);
	memcpy(d->stage + head + PES_HEADER, data, size);
	ret = ring_write(d, n);
	if (ret)
		return ret;
	pthread_mutex_lock(&d->lock);
	d->written += n;
	pthread_mutex_unlock(&d->lock);
	return send_cmd(d, VDEC_CMD_DATA, d->written, eos);
}

/* VC-1: no end of sequence code (the decoder stops at one), no B picture without its references */
static int feed_vc1(struct spurs_vdec *d, const void *data, size_t size, uint64_t pts, int has_pts)
{
	struct vc1_stamp s = { pts, has_pts, VC1_NONE, 0 };
	int ret = 0;

	s.type = vc1_scan(&d->vc1, data, &size);
	if (!size || (s.type == VC1_B && d->vc1.refs < 2))
		return 0;
	if (s.type != VC1_NONE) {
		pthread_mutex_lock(&d->lock);
		ret = vc1_push(&d->vc1, &s);
		pthread_mutex_unlock(&d->lock);
	}
	return ret ? ret : feed_locked(d, data, size, pts, has_pts, 0);
}

int spurs_vdec_feed(struct spurs_vdec *d, const void *data, size_t size, uint64_t pts, int has_pts)
{
	int ret;

	pthread_mutex_lock(&d->feed_lock);
	if (d->codec == SPURS_VDEC_VC1)
		ret = feed_vc1(d, data, size, pts, has_pts);
	else
		ret = feed_locked(d, data, size, pts, has_pts, 0);
	pthread_mutex_unlock(&d->feed_lock);
	return ret > 0 ? -EIO : ret;
}

int spurs_vdec_push_out(struct spurs_vdec *d, unsigned int n)
{
	const struct vc1_stamp s = { 0, 0, VC1_B, 1 };
	uint8_t b[VC1_FILLER_MAX];
	size_t size;
	int ret = 0;

	if (d->codec != SPURS_VDEC_VC1)
		return -ENOTSUP;
	pthread_mutex_lock(&d->feed_lock);
	size = vc1_filler(&d->vc1, b);
	if (!size)
		ret = -ENOTSUP;
	while (!ret && n--) {
		pthread_mutex_lock(&d->lock);
		ret = vc1_push(&d->vc1, &s);
		pthread_mutex_unlock(&d->lock);
		if (!ret)
			ret = feed_locked(d, b, size, 0, 0, 0);
	}
	pthread_mutex_unlock(&d->feed_lock);
	return ret > 0 ? -EIO : ret;
}

int spurs_vdec_flush(struct spurs_vdec *d)
{
	/* the MPEG-2 decoder completes the last picture only on a following start code */
	static const uint8_t seq_end[4] = { 0, 0, 1, 0xb7 };
	int ret;

	pthread_mutex_lock(&d->feed_lock);
	pthread_mutex_lock(&d->lock);
	ret = d->error;
	if (!ret && d->codec == SPURS_VDEC_VC1)
		ret = vc1_flush(&d->vc1);
	pthread_mutex_unlock(&d->lock);
	if (!ret && d->codec == SPURS_VDEC_MPEG2)
		ret = feed_locked(d, seq_end, sizeof(seq_end), 0, 0, 1);
	else if (!ret)
		ret = send_cmd(d, VDEC_CMD_DATA, d->written, 1);
	pthread_mutex_unlock(&d->feed_lock);
	return ret > 0 ? -EIO : ret;
}

int spurs_vdec_get_picture(struct spurs_vdec *d, int timeout_ms, struct spurs_vdec_picture *pic)
{
	struct timespec ts;
	int ret = 0;

	if (timeout_ms >= 0)
		deadline(&ts, timeout_ms);
	pthread_mutex_lock(&d->lock);
	for (;;) {
		uint32_t slots = d->filler_slots, i;

		d->filler_slots = 0;
		if (slots) {
			pthread_mutex_unlock(&d->lock);
			for (i = 0; i < 32; i++)
				if (slots >> i & 1)
					send_cmd(d, VDEC_CMD_RELEASE, i, 0);
			pthread_mutex_lock(&d->lock);
			continue;
		}
		if (d->npics || d->ends || d->error || ret)
			break;
		ret = timeout_ms ? wait_cond(d, timeout_ms > 0 ? &ts : NULL) : -ETIMEDOUT;
	}
	if (d->npics) {
		*pic = d->pics[0];
		memmove(d->pics, d->pics + 1, --d->npics * sizeof(*d->pics));
		ret = 0;
	} else if (d->ends) {
		d->ends--;
		ret = 1;
	} else if (!ret) {
		ret = d->error;
	}
	pthread_mutex_unlock(&d->lock);
	return ret;
}

int spurs_vdec_read_picture(struct spurs_vdec *d, const struct spurs_vdec_picture *pic,
			    uint8_t *y, size_t y_pitch, uint8_t *uv, size_t uv_pitch)
{
	uint32_t ch = (pic->height + 1) / 2, cw = 2 * ((pic->width + 1) / 2), size, i;
	int ret;

	if (pic->slot >= d->nslots)
		return -ENODATA;
	size = pic->uv_offset + pic->pitch * ch;
	if (size > d->slot_size || pic->uv_offset < pic->pitch * pic->height)
		return -EINVAL;
	ret = spurs_read(d->s, d->out_mem, pic->slot * d->slot_size, d->rbuf, size);
	if (ret)
		return ret > 0 ? -EIO : ret;
	for (i = 0; i < pic->height; i++)
		memcpy(y + i * y_pitch, d->rbuf + i * pic->pitch, pic->width);
	for (i = 0; i < ch; i++)
		memcpy(uv + i * uv_pitch, d->rbuf + pic->uv_offset + i * pic->pitch, cw);
	return 0;
}

int spurs_vdec_release_picture(struct spurs_vdec *d, const struct spurs_vdec_picture *pic)
{
	int ret;

	if (pic->slot >= d->nslots)
		return 0;
	ret = send_cmd(d, VDEC_CMD_RELEASE, pic->slot, 0);
	return ret > 0 ? -EIO : ret;
}

uint64_t spurs_vdec_version(struct spurs_vdec *d)
{
	uint64_t v;

	pthread_mutex_lock(&d->lock);
	v = d->version;
	pthread_mutex_unlock(&d->lock);
	return v;
}
