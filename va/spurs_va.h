/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SpursEngine VA-API driver: objects shared by the driver files.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_VA_H
#define SPURS_VA_H

#include <pthread.h>
#include <stdint.h>
#include <va/va_backend.h>

#define ID_CONFIG	0x01000000u
#define ID_CONTEXT	0x02000000u
#define ID_SURFACE	0x03000000u
#define ID_BUFFER	0x04000000u
#define ID_IMAGE	0x05000000u
#define ID_ENCODER	0x06000000u
#define ID_INDEX	0x00ffffffu

#define MAX_WIDTH	1920
#define MAX_HEIGHT	1088
#define MIN_ENC_WIDTH	320
#define MIN_ENC_HEIGHT	240

struct heap {
	void **obj;
	unsigned int n;
	uint32_t base;
};

struct drv {
	struct spurs *s;
	uint32_t units;			/* spurs_info units: 1 H.264, 2 MPEG-2 decoder, 4 MPEG-2, 8 H.264 encoder */
	pthread_mutex_t lock;		/* every object and the decode state */
	pthread_cond_t cond;		/* surface status changes, CLOCK_MONOTONIC */
	struct heap configs, contexts, encoders, surfaces, buffers, images;
	int udmabuf;
};

struct config {
	VAProfile profile;
	VAEntrypoint entrypoint;
	uint32_t rc_mode;		/* encoding: VA_RC_CBR or VA_RC_VBR */
};

struct surface {
	unsigned int width, height, pitch, rows;
	size_t size;
	int fd;				/* memfd, for the export */
	uint8_t *map;
	VAContextID ctx;		/* decoding into it */
	uint64_t tag;			/* of the access unit decoding into it */
	int pending, busy;
	int lost;			/* the decoder lost the picture */
	uint64_t wait_since;		/* ms, someone waits for the picture */
	VASurfaceDecodeMBErrors errors[2];
};

struct buffer {
	VABufferType type;
	unsigned int size, num, alloc_num;
	uint8_t *data;
	VASurfaceID derived;		/* VA_INVALID_ID or the surface whose memory this is */
	/* VAEncCodedBufferType: the coded picture of the encoder context's tag */
	int coded;
	VAContextID enc;
	uint64_t tag;
	VACodedBufferSegment seg;
};

enum { CODED_NONE, CODED_PENDING, CODED_READY, CODED_ERROR };

struct image {
	VAImage image;
};

struct ctx;
struct enc;

void *heap_get(struct heap *h, uint32_t id);
uint64_t now_ms(void);
void drv_wait(struct drv *drv, uint64_t ms);

/* decode.c, the drv lock held unless noted */
VAStatus ctx_create(struct drv *drv, VAProfile profile, int width, int height, struct ctx **out);	/* drv lock not held */
void ctx_set_id(struct ctx *c, VAContextID id);
/* out of the heap: waits for its users, stops it */
void ctx_drain(struct ctx *c);
void ctx_detach(struct ctx *c);
void ctx_destroy(struct ctx *c);					/* drv lock not held */
VAStatus ctx_begin(struct ctx *c, VASurfaceID target);
VAStatus ctx_render(struct ctx *c, struct buffer *b);
/* called with drv lock, returns with it; feeds without it */
VAStatus ctx_end(struct ctx *c);
VAStatus surface_wait(struct drv *drv, VASurfaceID id, uint64_t timeout_ns);
VAStatus surface_status(struct drv *drv, VASurfaceID id, VASurfaceStatus *status);
void surface_forget(struct drv *drv, struct surface *s);

/* encode.c, the same locking as the decoding contexts */
VAStatus enc_create(struct drv *drv, VAProfile profile, uint32_t rc_mode, struct enc **out);
void enc_set_id(struct enc *c, VAContextID id);
void enc_detach(struct enc *c);
void enc_destroy(struct enc *c);
VAStatus enc_begin(struct enc *c, VASurfaceID target);
VAStatus enc_render(struct enc *c, struct buffer *b);
VAStatus enc_end(struct enc *c);
/* the coded picture of a coded buffer */
VAStatus coded_wait(struct drv *drv, VABufferID id, uint64_t timeout_ns);

#endif
