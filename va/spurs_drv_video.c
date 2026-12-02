// SPDX-License-Identifier: GPL-2.0
/*
 * spurs_drv_video: VA-API driver for the SpursEngine's MPEG-2, H.264 and VC-1
 * hardware decoders and encoders, through libspurs.
 *
 * Surfaces are NV12 in host memory (memfd, exported as DMABuf through
 * udmabuf); decoding is in decode.c, the stream headers in bitstream.c,
 * encoding in encode.c.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <drm/drm_fourcc.h>
#include <linux/udmabuf.h>
#include <va/va_drmcommon.h>

#include "spurs.h"
#include "spurs_va.h"

#define INIT_NAME2(major, minor)	__vaDriverInit_##major##_##minor
#define INIT_NAME(major, minor)		INIT_NAME2(major, minor)
#define VA_DRIVER_INIT_FUNC		INIT_NAME(VA_MAJOR_VERSION, VA_MINOR_VERSION)

#define ALIGN(x, a)	(((x) + (a) - 1) / (a) * (a))
#define DRV(ctx)	((struct drv *)(ctx)->pDriverData)

static const VAImageFormat nv12_format = { .fourcc = VA_FOURCC_NV12, .byte_order = VA_LSB_FIRST,
					   .bits_per_pixel = 12 };

/* object tables: an id is the table base plus the slot */
static uint32_t heap_add(struct heap *h, void *obj)
{
	unsigned int i;

	for (i = 0; i < h->n && h->obj[i]; i++)
		;
	if (i == h->n) {
		unsigned int n = h->n ? 2 * h->n : 16;
		void **p;

		if (n > ID_INDEX + 1u)
			return VA_INVALID_ID;
		p = realloc(h->obj, n * sizeof(*p));
		if (!p)
			return VA_INVALID_ID;
		memset(p + h->n, 0, (n - h->n) * sizeof(*p));
		h->obj = p;
		h->n = n;
	}
	h->obj[i] = obj;
	return h->base | i;
}

void *heap_get(struct heap *h, uint32_t id)
{
	if ((id & ~ID_INDEX) != h->base || (id & ID_INDEX) >= h->n)
		return NULL;
	return h->obj[id & ID_INDEX];
}

static void heap_del(struct heap *h, uint32_t id)
{
	if (heap_get(h, id))
		h->obj[id & ID_INDEX] = NULL;
}

uint64_t now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

void drv_wait(struct drv *drv, uint64_t ms)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	ts.tv_sec += ms / 1000;
	ts.tv_nsec += (long)(ms % 1000) * 1000000;
	if (ts.tv_nsec >= 1000000000) {
		ts.tv_sec++;
		ts.tv_nsec -= 1000000000;
	}
	pthread_cond_timedwait(&drv->cond, &drv->lock, &ts);
}

/* the codec units a profile and entry point need */
static uint32_t units_needed(VAProfile p, VAEntrypoint ep)
{
	switch (p) {
	case VAProfileMPEG2Simple:
	case VAProfileMPEG2Main:
		return ep == VAEntrypointVLD ? 2 : ep == VAEntrypointEncSlice ? 4 : 0;
	case VAProfileH264ConstrainedBaseline:
	case VAProfileH264Main:
	case VAProfileH264High:
		return ep == VAEntrypointVLD ? 1 : ep == VAEntrypointEncSlice ? 8 : 0;
	case VAProfileVC1Advanced:	/* not Simple and Main: the decoder takes the Advanced Profile only */
		return ep == VAEntrypointVLD ? 1 : 0;
	default:
		return 0;
	}
}

static int supported(struct drv *drv, VAProfile p, VAEntrypoint ep)
{
	uint32_t u = units_needed(p, ep);

	return u && (drv->units & u);
}

static int profile_supported(struct drv *drv, VAProfile p)
{
	return supported(drv, p, VAEntrypointVLD) || supported(drv, p, VAEntrypointEncSlice);
}

static VAStatus query_config_profiles(VADriverContextP ctx, VAProfile *list, int *num)
{
	static const VAProfile all[] = { VAProfileMPEG2Simple, VAProfileMPEG2Main,
					 VAProfileH264ConstrainedBaseline, VAProfileH264Main,
					 VAProfileH264High, VAProfileVC1Advanced };
	unsigned int i;
	int n = 0;

	for (i = 0; i < sizeof(all) / sizeof(all[0]); i++)
		if (profile_supported(DRV(ctx), all[i]))
			list[n++] = all[i];
	*num = n;
	return VA_STATUS_SUCCESS;
}

static VAStatus query_config_entrypoints(VADriverContextP ctx, VAProfile profile, VAEntrypoint *list,
					 int *num)
{
	int n = 0;

	if (!profile_supported(DRV(ctx), profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (supported(DRV(ctx), profile, VAEntrypointVLD))
		list[n++] = VAEntrypointVLD;
	if (supported(DRV(ctx), profile, VAEntrypointEncSlice))
		list[n++] = VAEntrypointEncSlice;
	*num = n;
	return VA_STATUS_SUCCESS;
}

/*
 * Encoding: the encoders write the headers themselves and choose the
 * picture types; one L0 reference and none in L1 keep clients at I and P
 * pictures in display order, one slice per picture.
 */
static uint32_t attrib_value(VAProfile p, VAEntrypoint ep, VAConfigAttribType type)
{
	const int enc = ep == VAEntrypointEncSlice;

	switch (type) {
	case VAConfigAttribRTFormat:
		return VA_RT_FORMAT_YUV420;
	case VAConfigAttribMaxPictureWidth:
		return MAX_WIDTH;
	case VAConfigAttribMaxPictureHeight:
		return MAX_HEIGHT;
	case VAConfigAttribDecSliceMode:
		return enc ? VA_ATTRIB_NOT_SUPPORTED : VA_DEC_SLICE_MODE_NORMAL;
	case VAConfigAttribRateControl:
		return enc ? VA_RC_CBR | VA_RC_VBR : VA_ATTRIB_NOT_SUPPORTED;
	case VAConfigAttribEncPackedHeaders:
		return enc ? VA_ENC_PACKED_HEADER_NONE : VA_ATTRIB_NOT_SUPPORTED;
	case VAConfigAttribEncMaxRefFrames:
		return enc ? 1 : VA_ATTRIB_NOT_SUPPORTED;
	case VAConfigAttribEncMaxSlices:
		return enc ? 1 : VA_ATTRIB_NOT_SUPPORTED;
	case VAConfigAttribEncInterlaced:
		return !enc ? VA_ATTRIB_NOT_SUPPORTED :
		       p == VAProfileH264ConstrainedBaseline ? VA_ENC_INTERLACED_NONE :
		       p == VAProfileH264Main || p == VAProfileH264High ? VA_ENC_INTERLACED_FIELD :
		       VA_ENC_INTERLACED_FRAME;
	default:
		return VA_ATTRIB_NOT_SUPPORTED;
	}
}

static VAStatus get_config_attributes(VADriverContextP ctx, VAProfile profile, VAEntrypoint entrypoint,
				      VAConfigAttrib *list, int num)
{
	int i;

	if (!profile_supported(DRV(ctx), profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (!supported(DRV(ctx), profile, entrypoint))
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
	for (i = 0; i < num; i++)
		list[i].value = attrib_value(profile, entrypoint, list[i].type);
	return VA_STATUS_SUCCESS;
}

static VAStatus create_config(VADriverContextP ctx, VAProfile profile, VAEntrypoint entrypoint,
			      VAConfigAttrib *list, int num, VAConfigID *id)
{
	struct drv *drv = DRV(ctx);
	uint32_t rc_mode = VA_RC_CBR;
	struct config *c;
	int i;

	if (!profile_supported(drv, profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (!supported(drv, profile, entrypoint))
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
	for (i = 0; i < num; i++) {
		uint32_t v = list[i].value;

		switch (list[i].type) {
		case VAConfigAttribRTFormat:
			if (!(v & VA_RT_FORMAT_YUV420))
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
			break;
		case VAConfigAttribDecSliceMode:
			if (entrypoint != VAEntrypointVLD || v != VA_DEC_SLICE_MODE_NORMAL)
				return VA_STATUS_ERROR_INVALID_VALUE;
			break;
		case VAConfigAttribRateControl:
			if (entrypoint != VAEntrypointEncSlice || (v != VA_RC_CBR && v != VA_RC_VBR))
				return VA_STATUS_ERROR_INVALID_VALUE;
			rc_mode = v;
			break;
		case VAConfigAttribEncPackedHeaders:
			if (entrypoint != VAEntrypointEncSlice || v != VA_ENC_PACKED_HEADER_NONE)
				return VA_STATUS_ERROR_INVALID_VALUE;
			break;
		case VAConfigAttribEncInterlaced:
			if (entrypoint != VAEntrypointEncSlice ||
			    (v & ~attrib_value(profile, entrypoint, VAConfigAttribEncInterlaced)))
				return VA_STATUS_ERROR_INVALID_VALUE;
			break;
		default:
			break;
		}
	}
	c = calloc(1, sizeof(*c));
	if (!c)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	c->profile = profile;
	c->entrypoint = entrypoint;
	c->rc_mode = rc_mode;
	pthread_mutex_lock(&drv->lock);
	*id = heap_add(&drv->configs, c);
	pthread_mutex_unlock(&drv->lock);
	if (*id == VA_INVALID_ID) {
		free(c);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus destroy_config(VADriverContextP ctx, VAConfigID id)
{
	struct drv *drv = DRV(ctx);
	struct config *c;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->configs, id);
	heap_del(&drv->configs, id);
	pthread_mutex_unlock(&drv->lock);
	if (!c)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	free(c);
	return VA_STATUS_SUCCESS;
}

static VAStatus query_config_attributes(VADriverContextP ctx, VAConfigID id, VAProfile *profile,
					VAEntrypoint *entrypoint, VAConfigAttrib *list, int *num)
{
	static const VAConfigAttribType types[] = { VAConfigAttribRTFormat, VAConfigAttribMaxPictureWidth,
						    VAConfigAttribMaxPictureHeight, VAConfigAttribRateControl,
						    VAConfigAttribEncPackedHeaders, VAConfigAttribEncMaxRefFrames,
						    VAConfigAttribEncMaxSlices, VAConfigAttribEncInterlaced };
	struct drv *drv = DRV(ctx);
	struct config *c;
	unsigned int i;
	uint32_t rc_mode = 0;
	int n = 0;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->configs, id);
	if (c) {
		*profile = c->profile;
		*entrypoint = c->entrypoint;
		rc_mode = c->rc_mode;
	}
	pthread_mutex_unlock(&drv->lock);
	if (!c)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	for (i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
		uint32_t v = attrib_value(*profile, *entrypoint, types[i]);

		if (v == VA_ATTRIB_NOT_SUPPORTED)
			continue;
		list[n].type = types[i];
		list[n++].value = types[i] == VAConfigAttribRateControl ? rc_mode : v;
	}
	*num = n;
	return VA_STATUS_SUCCESS;
}

/* NV12: luma pitch 256 aligned, height 32 aligned, chroma right after */
static VAStatus surface_new(struct drv *drv, unsigned int width, unsigned int height, VASurfaceID *id)
{
	struct surface *s = calloc(1, sizeof(*s));
	long page = sysconf(_SC_PAGESIZE);

	if (!s)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	s->width = width;
	s->height = height;
	s->pitch = ALIGN(width, 256);
	s->rows = ALIGN(height, 32);
	s->size = ALIGN((size_t)s->pitch * s->rows * 3 / 2, (size_t)(page > 0 ? page : 4096));
	s->ctx = VA_INVALID_ID;
	s->map = MAP_FAILED;
	s->fd = memfd_create("spurs-va-surface", MFD_CLOEXEC | MFD_ALLOW_SEALING);
	if (s->fd >= 0 && !ftruncate(s->fd, s->size) && !fcntl(s->fd, F_ADD_SEALS, F_SEAL_SHRINK))
		s->map = mmap(NULL, s->size, PROT_READ | PROT_WRITE, MAP_SHARED, s->fd, 0);
	if (s->map == MAP_FAILED) {
		if (s->fd >= 0)
			close(s->fd);
		free(s);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	/* black */
	memset(s->map + (size_t)s->pitch * s->rows, 0x80, (size_t)s->pitch * s->rows / 2);
	pthread_mutex_lock(&drv->lock);
	*id = heap_add(&drv->surfaces, s);
	pthread_mutex_unlock(&drv->lock);
	if (*id == VA_INVALID_ID) {
		munmap(s->map, s->size);
		close(s->fd);
		free(s);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	return VA_STATUS_SUCCESS;
}

static void surface_free(struct surface *s)
{
	munmap(s->map, s->size);
	close(s->fd);
	free(s);
}

static VAStatus destroy_surfaces(VADriverContextP ctx, VASurfaceID *list, int num)
{
	struct drv *drv = DRV(ctx);
	VAStatus st = VA_STATUS_SUCCESS;
	int i;

	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < num; i++) {
		struct surface *s = heap_get(&drv->surfaces, list[i]);

		if (!s) {
			st = VA_STATUS_ERROR_INVALID_SURFACE;
			continue;
		}
		surface_forget(drv, s);
		heap_del(&drv->surfaces, list[i]);
		surface_free(s);
	}
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus create_surfaces2(VADriverContextP ctx, unsigned int format, unsigned int width,
				 unsigned int height, VASurfaceID *surfaces, unsigned int num,
				 VASurfaceAttrib *attribs, unsigned int nattribs)
{
	unsigned int i;
	VAStatus st;

	if (format != VA_RT_FORMAT_YUV420)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (!width || !height || width > MAX_WIDTH || height > MAX_HEIGHT)
		return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
	for (i = 0; i < nattribs; i++) {
		const VASurfaceAttrib *a = &attribs[i];

		if (!(a->flags & VA_SURFACE_ATTRIB_SETTABLE))
			continue;
		switch (a->type) {
		case VASurfaceAttribPixelFormat:
			if (a->value.type == VAGenericValueTypeInteger && (uint32_t)a->value.value.i != VA_FOURCC_NV12)
				return VA_STATUS_ERROR_INVALID_IMAGE_FORMAT;
			break;
		case VASurfaceAttribMemoryType:
			/* allocated here, importing memory is not supported */
			if (a->value.type == VAGenericValueTypeInteger &&
			    a->value.value.i != VA_SURFACE_ATTRIB_MEM_TYPE_VA &&
			    a->value.value.i != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
				return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;
			break;
		case VASurfaceAttribExternalBufferDescriptor:
			return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;
		default:
			break;
		}
	}
	for (i = 0; i < num; i++) {
		st = surface_new(DRV(ctx), width, height, &surfaces[i]);
		if (st) {
			destroy_surfaces(ctx, surfaces, i);
			return st;
		}
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus create_surfaces(VADriverContextP ctx, int width, int height, int format, int num,
				VASurfaceID *surfaces)
{
	if (width <= 0 || height <= 0 || num < 0)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	return create_surfaces2(ctx, format, width, height, surfaces, num, NULL, 0);
}

/* NV12 from 16x16 (encoding 320x240) to the codec maximum, exportable */
static unsigned int surface_attribs(VASurfaceAttrib *a, int enc)
{
	static const struct {
		VASurfaceAttribType type;
		uint32_t flags;
		int32_t value;
	} t[] = {
		{ VASurfaceAttribPixelFormat, VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
		  VA_FOURCC_NV12 },
		{ VASurfaceAttribMinWidth, VA_SURFACE_ATTRIB_GETTABLE, 16 },
		{ VASurfaceAttribMinHeight, VA_SURFACE_ATTRIB_GETTABLE, 16 },
		{ VASurfaceAttribMaxWidth, VA_SURFACE_ATTRIB_GETTABLE, MAX_WIDTH },
		{ VASurfaceAttribMaxHeight, VA_SURFACE_ATTRIB_GETTABLE, MAX_HEIGHT },
		{ VASurfaceAttribMemoryType, VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
		  VA_SURFACE_ATTRIB_MEM_TYPE_VA | VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 },
	};
	unsigned int i;

	for (i = 0; a && i < sizeof(t) / sizeof(t[0]); i++) {
		memset(&a[i], 0, sizeof(a[i]));
		a[i].type = t[i].type;
		a[i].flags = t[i].flags;
		a[i].value.type = VAGenericValueTypeInteger;
		a[i].value.value.i = t[i].value;
		if (enc && t[i].type == VASurfaceAttribMinWidth)
			a[i].value.value.i = MIN_ENC_WIDTH;
		if (enc && t[i].type == VASurfaceAttribMinHeight)
			a[i].value.value.i = MIN_ENC_HEIGHT;
	}
	return sizeof(t) / sizeof(t[0]);
}

static VAStatus query_surface_attributes(VADriverContextP ctx, VAConfigID config, VASurfaceAttrib *list,
					 unsigned int *num)
{
	struct drv *drv = DRV(ctx);
	unsigned int n = surface_attribs(NULL, 0);
	struct config *c;
	int enc = 0;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->configs, config);
	if (c)
		enc = c->entrypoint == VAEntrypointEncSlice;
	pthread_mutex_unlock(&drv->lock);
	if (!c)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	if (!list) {
		*num = n;
		return VA_STATUS_SUCCESS;
	}
	if (*num < n) {
		*num = n;
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
	}
	*num = surface_attribs(list, enc);
	return VA_STATUS_SUCCESS;
}

static VAStatus get_surface_attributes(VADriverContextP ctx, VAConfigID config, VASurfaceAttrib *list,
				       unsigned int num)
{
	struct drv *drv = DRV(ctx);
	VASurfaceAttrib all[6];
	struct config *c;
	unsigned int i, j, n;
	int enc = 0;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->configs, config);
	if (c)
		enc = c->entrypoint == VAEntrypointEncSlice;
	pthread_mutex_unlock(&drv->lock);
	n = surface_attribs(all, enc);
	for (i = 0; i < num; i++) {
		list[i].flags = VA_SURFACE_ATTRIB_NOT_SUPPORTED;
		for (j = 0; j < n; j++)
			if (all[j].type == list[i].type)
				list[i] = all[j];
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus create_encoder(struct drv *drv, VAProfile profile, uint32_t rc_mode, int width, int height,
			       VAContextID *id)
{
	struct enc *e;
	VAStatus st;

	if (width < MIN_ENC_WIDTH || height < MIN_ENC_HEIGHT)
		return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
	st = enc_create(drv, profile, rc_mode, &e);
	if (st)
		return st;
	pthread_mutex_lock(&drv->lock);
	*id = heap_add(&drv->encoders, e);
	enc_set_id(e, *id);
	if (*id == VA_INVALID_ID)
		enc_detach(e);
	pthread_mutex_unlock(&drv->lock);
	if (*id == VA_INVALID_ID) {
		enc_destroy(e);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus create_context(VADriverContextP ctx, VAConfigID config, int width, int height, int flag,
			       VASurfaceID *targets, int ntargets, VAContextID *id)
{
	struct drv *drv = DRV(ctx);
	struct config *cfg;
	VAProfile profile = VAProfileNone;
	VAEntrypoint ep = VAEntrypointVLD;
	uint32_t rc_mode = 0;
	struct ctx *c;
	VAStatus st;

	(void)flag;
	(void)targets;
	(void)ntargets;
	pthread_mutex_lock(&drv->lock);
	cfg = heap_get(&drv->configs, config);
	if (cfg) {
		profile = cfg->profile;
		ep = cfg->entrypoint;
		rc_mode = cfg->rc_mode;
	}
	pthread_mutex_unlock(&drv->lock);
	if (!cfg)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	if (width <= 0 || height <= 0 || width > MAX_WIDTH || height > MAX_HEIGHT)
		return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
	if (ep == VAEntrypointEncSlice)
		return create_encoder(drv, profile, rc_mode, width, height, id);
	st = ctx_create(drv, profile, width, height, &c);
	if (st)
		return st;
	pthread_mutex_lock(&drv->lock);
	*id = heap_add(&drv->contexts, c);
	ctx_set_id(c, *id);
	if (*id == VA_INVALID_ID)
		ctx_detach(c);
	pthread_mutex_unlock(&drv->lock);
	if (*id == VA_INVALID_ID) {
		ctx_destroy(c);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus destroy_context(VADriverContextP ctx, VAContextID id)
{
	struct drv *drv = DRV(ctx);
	struct ctx *c;
	struct enc *e;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->contexts, id);
	if (c) {
		ctx_drain(c);
		heap_del(&drv->contexts, id);
		ctx_detach(c);
	}
	e = heap_get(&drv->encoders, id);
	if (e) {
		heap_del(&drv->encoders, id);
		enc_detach(e);
	}
	pthread_mutex_unlock(&drv->lock);
	if (c)
		ctx_destroy(c);
	if (e)
		enc_destroy(e);
	return c || e ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_INVALID_CONTEXT;
}

static uint32_t buffer_new(struct drv *drv, VABufferType type, unsigned int size, unsigned int num,
			   const void *data, VASurfaceID derived)
{
	struct buffer *b = calloc(1, sizeof(*b));
	size_t total = (size_t)size * num;
	uint32_t id;

	if (!b)
		return VA_INVALID_ID;
	b->type = type;
	b->size = size;
	b->num = b->alloc_num = num;
	b->derived = derived;
	if (derived == VA_INVALID_ID && type != VAEncCodedBufferType) {
		b->data = malloc(total ? total : 1);
		if (!b->data) {
			free(b);
			return VA_INVALID_ID;
		}
		if (data)
			memcpy(b->data, data, total);
	}
	pthread_mutex_lock(&drv->lock);
	id = heap_add(&drv->buffers, b);
	pthread_mutex_unlock(&drv->lock);
	if (id == VA_INVALID_ID) {
		free(b->data);
		free(b);
	}
	return id;
}

/* drv lock held */
static uint8_t *buffer_mem(struct drv *drv, struct buffer *b)
{
	struct surface *s;

	if (b->derived == VA_INVALID_ID)
		return b->data;
	s = heap_get(&drv->surfaces, b->derived);
	return s ? s->map : NULL;
}

static VAStatus create_buffer(VADriverContextP ctx, VAContextID context, VABufferType type, unsigned int size,
			      unsigned int num, void *data, VABufferID *id)
{
	(void)context;
	if (size && num > UINT32_MAX / size)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	*id = buffer_new(DRV(ctx), type, size, num, data, VA_INVALID_ID);
	return *id == VA_INVALID_ID ? VA_STATUS_ERROR_ALLOCATION_FAILED : VA_STATUS_SUCCESS;
}

static VAStatus buffer_set_num_elements(VADriverContextP ctx, VABufferID id, unsigned int num)
{
	struct drv *drv = DRV(ctx);
	VAStatus st = VA_STATUS_SUCCESS;
	struct buffer *b;

	pthread_mutex_lock(&drv->lock);
	b = heap_get(&drv->buffers, id);
	if (!b)
		st = VA_STATUS_ERROR_INVALID_BUFFER;
	else if (num > b->alloc_num)
		st = VA_STATUS_ERROR_INVALID_PARAMETER;
	else
		b->num = num;
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus map_buffer(VADriverContextP ctx, VABufferID id, void **p)
{
	struct drv *drv = DRV(ctx);
	struct buffer *b;
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	b = heap_get(&drv->buffers, id);
	if (b && b->type == VAEncCodedBufferType) {
		/* a lost picture maps as an empty segment */
		st = coded_wait(drv, id, VA_TIMEOUT_INFINITE);
		b = heap_get(&drv->buffers, id);
		*p = b ? &b->seg : NULL;
		pthread_mutex_unlock(&drv->lock);
		return st == VA_STATUS_ERROR_ENCODING_ERROR ? VA_STATUS_SUCCESS : st;
	}
	*p = b ? buffer_mem(drv, b) : NULL;
	pthread_mutex_unlock(&drv->lock);
	if (!b)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	return *p ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_INVALID_SURFACE;
}

static VAStatus map_buffer2(VADriverContextP ctx, VABufferID id, void **p, uint32_t flags)
{
	(void)flags;
	return map_buffer(ctx, id, p);
}

static VAStatus unmap_buffer(VADriverContextP ctx, VABufferID id)
{
	struct drv *drv = DRV(ctx);
	struct buffer *b;

	pthread_mutex_lock(&drv->lock);
	b = heap_get(&drv->buffers, id);
	pthread_mutex_unlock(&drv->lock);
	return b ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_INVALID_BUFFER;
}

static void buffer_free(struct buffer *b)
{
	free(b->seg.buf);
	free(b->data);
	free(b);
}

static VAStatus destroy_buffer(VADriverContextP ctx, VABufferID id)
{
	struct drv *drv = DRV(ctx);
	struct buffer *b;

	pthread_mutex_lock(&drv->lock);
	b = heap_get(&drv->buffers, id);
	heap_del(&drv->buffers, id);
	pthread_mutex_unlock(&drv->lock);
	if (!b)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	buffer_free(b);
	return VA_STATUS_SUCCESS;
}

static VAStatus buffer_info(VADriverContextP ctx, VABufferID id, VABufferType *type, unsigned int *size,
			    unsigned int *num)
{
	struct drv *drv = DRV(ctx);
	struct buffer *b;

	pthread_mutex_lock(&drv->lock);
	b = heap_get(&drv->buffers, id);
	if (b) {
		*type = b->type;
		*size = b->size;
		*num = b->num;
	}
	pthread_mutex_unlock(&drv->lock);
	return b ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_INVALID_BUFFER;
}

static VAStatus begin_picture(VADriverContextP ctx, VAContextID context, VASurfaceID target)
{
	struct drv *drv = DRV(ctx);
	struct ctx *c;
	struct enc *e;
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->contexts, context);
	e = heap_get(&drv->encoders, context);
	st = c ? ctx_begin(c, target) : e ? enc_begin(e, target) : VA_STATUS_ERROR_INVALID_CONTEXT;
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus render_picture(VADriverContextP ctx, VAContextID context, VABufferID *buffers, int num)
{
	struct drv *drv = DRV(ctx);
	VAStatus st = VA_STATUS_SUCCESS;
	struct ctx *c;
	struct enc *e;
	int i;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->contexts, context);
	e = heap_get(&drv->encoders, context);
	if (!c && !e)
		st = VA_STATUS_ERROR_INVALID_CONTEXT;
	for (i = 0; !st && i < num; i++) {
		struct buffer *b = heap_get(&drv->buffers, buffers[i]);

		st = !b ? VA_STATUS_ERROR_INVALID_BUFFER : c ? ctx_render(c, b) : enc_render(e, b);
	}
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus end_picture(VADriverContextP ctx, VAContextID context)
{
	struct drv *drv = DRV(ctx);
	struct ctx *c;
	struct enc *e;
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	c = heap_get(&drv->contexts, context);
	e = heap_get(&drv->encoders, context);
	st = c ? ctx_end(c) : e ? enc_end(e) : VA_STATUS_ERROR_INVALID_CONTEXT;
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus sync_surface2(VADriverContextP ctx, VASurfaceID surface, uint64_t timeout_ns)
{
	struct drv *drv = DRV(ctx);
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	st = surface_wait(drv, surface, timeout_ns);
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus sync_surface(VADriverContextP ctx, VASurfaceID surface)
{
	return sync_surface2(ctx, surface, VA_TIMEOUT_INFINITE);
}

static VAStatus query_surface_status(VADriverContextP ctx, VASurfaceID surface, VASurfaceStatus *status)
{
	struct drv *drv = DRV(ctx);
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	st = surface_status(drv, surface, status);
	pthread_mutex_unlock(&drv->lock);
	return st;
}

/* a lost picture: all macroblocks */
static VAStatus query_surface_error(VADriverContextP ctx, VASurfaceID surface, VAStatus error_status,
				    void **error_info)
{
	struct drv *drv = DRV(ctx);
	struct surface *s;

	if (error_status != VA_STATUS_ERROR_DECODING_ERROR)
		return VA_STATUS_ERROR_UNIMPLEMENTED;
	pthread_mutex_lock(&drv->lock);
	s = heap_get(&drv->surfaces, surface);
	if (s) {
		memset(s->errors, 0, sizeof(s->errors));
		s->errors[0].status = s->lost ? 1 : -1;
		s->errors[0].end_mb = ALIGN(s->width, 16) / 16 * (ALIGN(s->height, 16) / 16) - 1;
		s->errors[0].num_mb = s->errors[0].end_mb + 1;
		s->errors[0].decode_error_type = VADecodeMBError;
		s->errors[1].status = -1;
		*error_info = s->errors;
	}
	pthread_mutex_unlock(&drv->lock);
	return s ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_INVALID_SURFACE;
}

static VAStatus query_image_formats(VADriverContextP ctx, VAImageFormat *list, int *num)
{
	(void)ctx;
	list[0] = nv12_format;
	*num = 1;
	return VA_STATUS_SUCCESS;
}

/* drv lock not held */
static VAStatus image_new(struct drv *drv, unsigned int width, unsigned int height, unsigned int pitch,
			  unsigned int rows, VASurfaceID derived, VAImage *out)
{
	struct image *img = calloc(1, sizeof(*img));
	VAImage *i;

	if (!img)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	i = &img->image;
	i->format = nv12_format;
	i->width = width;
	i->height = height;
	i->num_planes = 2;
	i->pitches[0] = i->pitches[1] = pitch;
	i->offsets[1] = pitch * rows;
	i->data_size = pitch * rows * 3 / 2;
	i->buf = buffer_new(drv, VAImageBufferType, i->data_size, 1, NULL, derived);
	if (i->buf == VA_INVALID_ID) {
		free(img);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	pthread_mutex_lock(&drv->lock);
	i->image_id = heap_add(&drv->images, img);
	pthread_mutex_unlock(&drv->lock);
	if (i->image_id == VA_INVALID_ID) {
		struct buffer *b;

		pthread_mutex_lock(&drv->lock);
		b = heap_get(&drv->buffers, i->buf);
		heap_del(&drv->buffers, i->buf);
		pthread_mutex_unlock(&drv->lock);
		buffer_free(b);
		free(img);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	*out = *i;
	return VA_STATUS_SUCCESS;
}

static VAStatus create_image(VADriverContextP ctx, VAImageFormat *format, int width, int height,
			     VAImage *image)
{
	if (format->fourcc != VA_FOURCC_NV12)
		return VA_STATUS_ERROR_INVALID_IMAGE_FORMAT;
	if (width <= 0 || height <= 0 || width > 16384 || height > 16384)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	return image_new(DRV(ctx), width, height, ALIGN(width, 64), ALIGN(height, 2), VA_INVALID_ID, image);
}

static VAStatus derive_image(VADriverContextP ctx, VASurfaceID surface, VAImage *image)
{
	struct drv *drv = DRV(ctx);
	unsigned int w = 0, h = 0, pitch = 0, rows = 0;
	struct surface *s;
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	st = surface_wait(drv, surface, VA_TIMEOUT_INFINITE);
	s = heap_get(&drv->surfaces, surface);
	if (s) {
		w = s->width;
		h = s->height;
		pitch = s->pitch;
		rows = s->rows;
	}
	pthread_mutex_unlock(&drv->lock);
	if (!s)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (st)
		return st;
	return image_new(drv, w, h, pitch, rows, surface, image);
}

static VAStatus destroy_image(VADriverContextP ctx, VAImageID id)
{
	struct drv *drv = DRV(ctx);
	struct buffer *b = NULL;
	struct image *img;

	pthread_mutex_lock(&drv->lock);
	img = heap_get(&drv->images, id);
	if (img) {
		b = heap_get(&drv->buffers, img->image.buf);
		heap_del(&drv->buffers, img->image.buf);
		heap_del(&drv->images, id);
	}
	pthread_mutex_unlock(&drv->lock);
	if (!img)
		return VA_STATUS_ERROR_INVALID_IMAGE;
	if (b)
		buffer_free(b);
	free(img);
	return VA_STATUS_SUCCESS;
}

/* NV12 rectangle copy, x and y even */
static void copy_nv12(uint8_t *dst, unsigned int dpitch, unsigned int doff, const uint8_t *src,
		      unsigned int spitch, unsigned int soff, unsigned int sx, unsigned int sy, unsigned int dx,
		      unsigned int dy, unsigned int w, unsigned int h)
{
	unsigned int i;

	for (i = 0; i < h; i++)
		memcpy(dst + (size_t)(dy + i) * dpitch + dx, src + (size_t)(sy + i) * spitch + sx, w);
	for (i = 0; i < (h + 1) / 2; i++)
		memcpy(dst + doff + (size_t)(dy / 2 + i) * dpitch + dx,
		       src + soff + (size_t)(sy / 2 + i) * spitch + sx, (w + 1) & ~1u);
}

/* drv lock held: the image and its memory */
static VAStatus image_mem(struct drv *drv, VAImageID id, VAImage **image, uint8_t **mem)
{
	struct image *img = heap_get(&drv->images, id);
	struct buffer *b;

	if (!img)
		return VA_STATUS_ERROR_INVALID_IMAGE;
	b = heap_get(&drv->buffers, img->image.buf);
	*mem = b ? buffer_mem(drv, b) : NULL;
	if (!*mem)
		return VA_STATUS_ERROR_INVALID_BUFFER;
	*image = &img->image;
	return VA_STATUS_SUCCESS;
}

static VAStatus get_image(VADriverContextP ctx, VASurfaceID surface, int x, int y, unsigned int width,
			  unsigned int height, VAImageID id)
{
	struct drv *drv = DRV(ctx);
	struct surface *s;
	VAImage *img;
	uint8_t *mem;
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	st = surface_wait(drv, surface, VA_TIMEOUT_INFINITE);
	s = heap_get(&drv->surfaces, surface);
	if (!st)
		st = image_mem(drv, id, &img, &mem);
	if (!st && (x < 0 || y < 0 || (x | y) & 1 || x + width > s->width || y + height > s->height ||
		    width > img->width || height > img->height))
		st = VA_STATUS_ERROR_INVALID_PARAMETER;
	if (!st)
		copy_nv12(mem, img->pitches[0], img->offsets[1], s->map, s->pitch, s->pitch * s->rows, x, y, 0, 0,
			  width, height);
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus put_image(VADriverContextP ctx, VASurfaceID surface, VAImageID id, int src_x, int src_y,
			  unsigned int src_width, unsigned int src_height, int dest_x, int dest_y,
			  unsigned int dest_width, unsigned int dest_height)
{
	struct drv *drv = DRV(ctx);
	struct surface *s;
	VAImage *img;
	uint8_t *mem;
	VAStatus st;

	if (src_width != dest_width || src_height != dest_height)
		return VA_STATUS_ERROR_UNIMPLEMENTED;
	pthread_mutex_lock(&drv->lock);
	s = heap_get(&drv->surfaces, surface);
	st = s ? image_mem(drv, id, &img, &mem) : VA_STATUS_ERROR_INVALID_SURFACE;
	if (!st && (src_x < 0 || src_y < 0 || dest_x < 0 || dest_y < 0 || (src_x | src_y | dest_x | dest_y) & 1 ||
		    src_x + src_width > img->width || src_y + src_height > img->height ||
		    dest_x + dest_width > s->width || dest_y + dest_height > s->height))
		st = VA_STATUS_ERROR_INVALID_PARAMETER;
	if (!st)
		copy_nv12(s->map, s->pitch, s->pitch * s->rows, mem, img->pitches[0], img->offsets[1], src_x,
			  src_y, dest_x, dest_y, src_width, src_height);
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus export_surface_handle(VADriverContextP ctx, VASurfaceID surface, uint32_t mem_type,
				      uint32_t flags, void *descriptor)
{
	struct drv *drv = DRV(ctx);
	VADRMPRIMESurfaceDescriptor *d = descriptor;
	struct udmabuf_create create = { .flags = UDMABUF_FLAGS_CLOEXEC };
	struct surface *s;
	int fd;

	if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
		return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;
	pthread_mutex_lock(&drv->lock);
	if (drv->udmabuf < 0)
		drv->udmabuf = open("/dev/udmabuf", O_RDWR | O_CLOEXEC);
	s = heap_get(&drv->surfaces, surface);
	if (!s || drv->udmabuf < 0) {
		pthread_mutex_unlock(&drv->lock);
		return s ? VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE : VA_STATUS_ERROR_INVALID_SURFACE;
	}
	create.memfd = s->fd;
	create.size = s->size;
	fd = ioctl(drv->udmabuf, UDMABUF_CREATE, &create);
	if (fd < 0) {
		pthread_mutex_unlock(&drv->lock);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}
	memset(d, 0, sizeof(*d));
	d->fourcc = VA_FOURCC_NV12;
	d->width = s->width;
	d->height = s->height;
	d->num_objects = 1;
	d->objects[0].fd = fd;
	d->objects[0].size = s->size;
	d->objects[0].drm_format_modifier = DRM_FORMAT_MOD_LINEAR;
	if (flags & VA_EXPORT_SURFACE_SEPARATE_LAYERS) {
		d->num_layers = 2;
		d->layers[0].drm_format = DRM_FORMAT_R8;
		d->layers[1].drm_format = DRM_FORMAT_GR88;
		d->layers[0].num_planes = d->layers[1].num_planes = 1;
		d->layers[0].pitch[0] = d->layers[1].pitch[0] = s->pitch;
		d->layers[1].offset[0] = s->pitch * s->rows;
	} else {
		d->num_layers = 1;
		d->layers[0].drm_format = DRM_FORMAT_NV12;
		d->layers[0].num_planes = 2;
		d->layers[0].pitch[0] = d->layers[0].pitch[1] = s->pitch;
		d->layers[0].offset[1] = s->pitch * s->rows;
	}
	pthread_mutex_unlock(&drv->lock);
	return VA_STATUS_SUCCESS;
}

static VAStatus terminate(VADriverContextP ctx)
{
	struct drv *drv = DRV(ctx);
	unsigned int i;

	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < drv->contexts.n; i++) {
		struct ctx *c = drv->contexts.obj[i];

		if (!c)
			continue;
		ctx_drain(c);
		drv->contexts.obj[i] = NULL;
		ctx_detach(c);
		pthread_mutex_unlock(&drv->lock);
		ctx_destroy(c);
		pthread_mutex_lock(&drv->lock);
	}
	for (i = 0; i < drv->encoders.n; i++) {
		struct enc *e = drv->encoders.obj[i];

		if (!e)
			continue;
		drv->encoders.obj[i] = NULL;
		enc_detach(e);
		pthread_mutex_unlock(&drv->lock);
		enc_destroy(e);
		pthread_mutex_lock(&drv->lock);
	}
	for (i = 0; i < drv->surfaces.n; i++)
		if (drv->surfaces.obj[i])
			surface_free(drv->surfaces.obj[i]);
	for (i = 0; i < drv->buffers.n; i++)
		if (drv->buffers.obj[i])
			buffer_free(drv->buffers.obj[i]);
	for (i = 0; i < drv->images.n; i++)
		free(drv->images.obj[i]);
	for (i = 0; i < drv->configs.n; i++)
		free(drv->configs.obj[i]);
	pthread_mutex_unlock(&drv->lock);
	free(drv->contexts.obj);
	free(drv->encoders.obj);
	free(drv->surfaces.obj);
	free(drv->buffers.obj);
	free(drv->images.obj);
	free(drv->configs.obj);
	if (drv->udmabuf >= 0)
		close(drv->udmabuf);
	spurs_close(drv->s);
	pthread_cond_destroy(&drv->cond);
	pthread_mutex_destroy(&drv->lock);
	free(drv);
	ctx->pDriverData = NULL;
	return VA_STATUS_SUCCESS;
}

/* what the hardware decoders have no use for */
static VAStatus put_surface(VADriverContextP ctx, VASurfaceID surface, void *draw, short srcx, short srcy,
			    unsigned short srcw, unsigned short srch, short destx, short desty,
			    unsigned short destw, unsigned short desth, VARectangle *cliprects,
			    unsigned int ncliprects, unsigned int flags)
{
	(void)ctx; (void)surface; (void)draw; (void)srcx; (void)srcy; (void)srcw; (void)srch;
	(void)destx; (void)desty; (void)destw; (void)desth; (void)cliprects; (void)ncliprects; (void)flags;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus set_image_palette(VADriverContextP ctx, VAImageID image, unsigned char *palette)
{
	(void)ctx; (void)image; (void)palette;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus query_subpicture_formats(VADriverContextP ctx, VAImageFormat *list, unsigned int *flags,
					 unsigned int *num)
{
	(void)ctx; (void)list; (void)flags;
	*num = 0;
	return VA_STATUS_SUCCESS;
}

static VAStatus create_subpicture(VADriverContextP ctx, VAImageID image, VASubpictureID *subpicture)
{
	(void)ctx; (void)image; (void)subpicture;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus destroy_subpicture(VADriverContextP ctx, VASubpictureID subpicture)
{
	(void)ctx; (void)subpicture;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus set_subpicture_image(VADriverContextP ctx, VASubpictureID subpicture, VAImageID image)
{
	(void)ctx; (void)subpicture; (void)image;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus set_subpicture_chromakey(VADriverContextP ctx, VASubpictureID subpicture, unsigned int min,
					 unsigned int max, unsigned int mask)
{
	(void)ctx; (void)subpicture; (void)min; (void)max; (void)mask;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus set_subpicture_global_alpha(VADriverContextP ctx, VASubpictureID subpicture, float alpha)
{
	(void)ctx; (void)subpicture; (void)alpha;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus associate_subpicture(VADriverContextP ctx, VASubpictureID subpicture, VASurfaceID *targets,
				     int num, short src_x, short src_y, unsigned short src_width,
				     unsigned short src_height, short dest_x, short dest_y,
				     unsigned short dest_width, unsigned short dest_height, unsigned int flags)
{
	(void)ctx; (void)subpicture; (void)targets; (void)num; (void)src_x; (void)src_y; (void)src_width;
	(void)src_height; (void)dest_x; (void)dest_y; (void)dest_width; (void)dest_height; (void)flags;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus deassociate_subpicture(VADriverContextP ctx, VASubpictureID subpicture, VASurfaceID *targets,
				       int num)
{
	(void)ctx; (void)subpicture; (void)targets; (void)num;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus query_display_attributes(VADriverContextP ctx, VADisplayAttribute *list, int *num)
{
	(void)ctx; (void)list;
	*num = 0;
	return VA_STATUS_SUCCESS;
}

static VAStatus get_display_attributes(VADriverContextP ctx, VADisplayAttribute *list, int num)
{
	(void)ctx; (void)list; (void)num;
	return VA_STATUS_ERROR_ATTR_NOT_SUPPORTED;
}

static VAStatus set_display_attributes(VADriverContextP ctx, VADisplayAttribute *list, int num)
{
	(void)ctx; (void)list; (void)num;
	return VA_STATUS_ERROR_ATTR_NOT_SUPPORTED;
}

static VAStatus lock_surface(VADriverContextP ctx, VASurfaceID surface, unsigned int *fourcc,
			     unsigned int *luma_stride, unsigned int *chroma_u_stride,
			     unsigned int *chroma_v_stride, unsigned int *luma_offset,
			     unsigned int *chroma_u_offset, unsigned int *chroma_v_offset,
			     unsigned int *buffer_name, void **buffer)
{
	(void)ctx; (void)surface; (void)fourcc; (void)luma_stride; (void)chroma_u_stride;
	(void)chroma_v_stride; (void)luma_offset; (void)chroma_u_offset; (void)chroma_v_offset;
	(void)buffer_name; (void)buffer;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus unlock_surface(VADriverContextP ctx, VASurfaceID surface)
{
	(void)ctx; (void)surface;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus acquire_buffer_handle(VADriverContextP ctx, VABufferID id, VABufferInfo *info)
{
	(void)ctx; (void)id; (void)info;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus release_buffer_handle(VADriverContextP ctx, VABufferID id)
{
	(void)ctx; (void)id;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus create_mf_context(VADriverContextP ctx, VAMFContextID *mf)
{
	(void)ctx; (void)mf;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus mf_add_context(VADriverContextP ctx, VAMFContextID mf, VAContextID context)
{
	(void)ctx; (void)mf; (void)context;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus mf_release_context(VADriverContextP ctx, VAMFContextID mf, VAContextID context)
{
	(void)ctx; (void)mf; (void)context;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus mf_submit(VADriverContextP ctx, VAMFContextID mf, VAContextID *contexts, int num)
{
	(void)ctx; (void)mf; (void)contexts; (void)num;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus create_buffer2(VADriverContextP ctx, VAContextID context, VABufferType type,
			       unsigned int width, unsigned int height, unsigned int *unit_size,
			       unsigned int *pitch, VABufferID *id)
{
	(void)ctx; (void)context; (void)type; (void)width; (void)height; (void)unit_size; (void)pitch;
	(void)id;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus query_processing_rate(VADriverContextP ctx, VAConfigID config,
				      VAProcessingRateParameter *param, unsigned int *rate)
{
	(void)ctx; (void)config; (void)param; (void)rate;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus sync_buffer(VADriverContextP ctx, VABufferID id, uint64_t timeout_ns)
{
	struct drv *drv = DRV(ctx);
	VAStatus st;

	pthread_mutex_lock(&drv->lock);
	st = coded_wait(drv, id, timeout_ns);
	pthread_mutex_unlock(&drv->lock);
	return st;
}

static VAStatus copy(VADriverContextP ctx, VACopyObject *dst, VACopyObject *src, VACopyOption option)
{
	(void)ctx; (void)dst; (void)src; (void)option;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static void set_vtable(struct VADriverVTable *v)
{
	v->vaTerminate = terminate;
	v->vaQueryConfigProfiles = query_config_profiles;
	v->vaQueryConfigEntrypoints = query_config_entrypoints;
	v->vaGetConfigAttributes = get_config_attributes;
	v->vaCreateConfig = create_config;
	v->vaDestroyConfig = destroy_config;
	v->vaQueryConfigAttributes = query_config_attributes;
	v->vaCreateSurfaces = create_surfaces;
	v->vaDestroySurfaces = destroy_surfaces;
	v->vaCreateContext = create_context;
	v->vaDestroyContext = destroy_context;
	v->vaCreateBuffer = create_buffer;
	v->vaBufferSetNumElements = buffer_set_num_elements;
	v->vaMapBuffer = map_buffer;
	v->vaUnmapBuffer = unmap_buffer;
	v->vaDestroyBuffer = destroy_buffer;
	v->vaBeginPicture = begin_picture;
	v->vaRenderPicture = render_picture;
	v->vaEndPicture = end_picture;
	v->vaSyncSurface = sync_surface;
	v->vaQuerySurfaceStatus = query_surface_status;
	v->vaQuerySurfaceError = query_surface_error;
	v->vaPutSurface = put_surface;
	v->vaQueryImageFormats = query_image_formats;
	v->vaCreateImage = create_image;
	v->vaDeriveImage = derive_image;
	v->vaDestroyImage = destroy_image;
	v->vaSetImagePalette = set_image_palette;
	v->vaGetImage = get_image;
	v->vaPutImage = put_image;
	v->vaQuerySubpictureFormats = query_subpicture_formats;
	v->vaCreateSubpicture = create_subpicture;
	v->vaDestroySubpicture = destroy_subpicture;
	v->vaSetSubpictureImage = set_subpicture_image;
	v->vaSetSubpictureChromakey = set_subpicture_chromakey;
	v->vaSetSubpictureGlobalAlpha = set_subpicture_global_alpha;
	v->vaAssociateSubpicture = associate_subpicture;
	v->vaDeassociateSubpicture = deassociate_subpicture;
	v->vaQueryDisplayAttributes = query_display_attributes;
	v->vaGetDisplayAttributes = get_display_attributes;
	v->vaSetDisplayAttributes = set_display_attributes;
	v->vaBufferInfo = buffer_info;
	v->vaLockSurface = lock_surface;
	v->vaUnlockSurface = unlock_surface;
	v->vaGetSurfaceAttributes = get_surface_attributes;
	v->vaCreateSurfaces2 = create_surfaces2;
	v->vaQuerySurfaceAttributes = query_surface_attributes;
	v->vaAcquireBufferHandle = acquire_buffer_handle;
	v->vaReleaseBufferHandle = release_buffer_handle;
	v->vaCreateMFContext = create_mf_context;
	v->vaMFAddContext = mf_add_context;
	v->vaMFReleaseContext = mf_release_context;
	v->vaMFSubmit = mf_submit;
	v->vaCreateBuffer2 = create_buffer2;
	v->vaQueryProcessingRate = query_processing_rate;
	v->vaExportSurfaceHandle = export_surface_handle;
	v->vaSyncSurface2 = sync_surface2;
	v->vaSyncBuffer = sync_buffer;
	v->vaCopy = copy;
	v->vaMapBuffer2 = map_buffer2;
}

__attribute__((visibility("default"))) VAStatus VA_DRIVER_INIT_FUNC(VADriverContextP ctx)
{
	struct spurs_info info;
	pthread_condattr_t ca;
	struct drv *drv;
	int ret;

	drv = calloc(1, sizeof(*drv));
	if (!drv)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	drv->s = spurs_open(0);
	if (!drv->s) {
		fprintf(stderr, "spurs_drv_video: no SpursEngine: %s\n", strerror(errno));
		free(drv);
		return VA_STATUS_ERROR_UNKNOWN;
	}
	ret = spurs_info(drv->s, &info);
	if (!ret && info.fw_state != SPURS_FW_RUNNING) {
		ret = spurs_boot(drv->s, 0, NULL);
		if (!ret)
			ret = spurs_info(drv->s, &info);
		if (!ret && info.fw_state != SPURS_FW_RUNNING)
			ret = -EIO;
	}
	drv->units = info.units & 15;
	if (ret || !drv->units) {
		fprintf(stderr, "spurs_drv_video: SpursEngine %s\n",
			ret ? spurs_strerror(ret) : "without video codecs");
		spurs_close(drv->s);
		free(drv);
		return VA_STATUS_ERROR_UNKNOWN;
	}
	pthread_mutex_init(&drv->lock, NULL);
	pthread_condattr_init(&ca);
	pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
	pthread_cond_init(&drv->cond, &ca);
	pthread_condattr_destroy(&ca);
	drv->configs.base = ID_CONFIG;
	drv->contexts.base = ID_CONTEXT;
	drv->encoders.base = ID_ENCODER;
	drv->surfaces.base = ID_SURFACE;
	drv->buffers.base = ID_BUFFER;
	drv->images.base = ID_IMAGE;
	drv->udmabuf = -1;

	ctx->pDriverData = drv;
	ctx->version_major = VA_MAJOR_VERSION;
	ctx->version_minor = VA_MINOR_VERSION;
	ctx->max_profiles = 6;
	ctx->max_entrypoints = 2;
	ctx->max_attributes = 8;
	ctx->max_image_formats = 1;
	ctx->max_subpic_formats = 1;	/* libva requires one, none are offered */
	ctx->max_display_attributes = 0;
	ctx->str_vendor = "SpursEngine";
	set_vtable(ctx->vtable);
	return VA_STATUS_SUCCESS;
}
