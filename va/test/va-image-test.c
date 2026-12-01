// SPDX-License-Identifier: GPL-2.0
/*
 * spurs_drv_video surface and image paths without decoding: vaPutImage,
 * vaGetImage, vaDeriveImage, surface attributes and the DMABuf export.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <X11/Xlib.h>
#include <va/va_x11.h>
#include <va/va_drmcommon.h>

#define CHECK(x) do { VAStatus st_ = (x); if (st_) { \
	fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, #x, vaErrorStr(st_)); exit(1); } } while (0)

static void fill(uint8_t *p, const VAImage *img, unsigned int seed)
{
	unsigned int x, y;

	for (y = 0; y < img->height; y++)
		for (x = 0; x < img->width; x++)
			p[img->offsets[0] + y * img->pitches[0] + x] = x * 7 + y * 3 + seed;
	for (y = 0; y < img->height / 2; y++)
		for (x = 0; x < img->width; x++)
			p[img->offsets[1] + y * img->pitches[1] + x] = x * 5 + y * 11 + seed;
}

static int compare(const uint8_t *a, const VAImage *ia, const uint8_t *b, const VAImage *ib)
{
	unsigned int y;

	for (y = 0; y < ia->height; y++)
		if (memcmp(a + ia->offsets[0] + y * ia->pitches[0], b + ib->offsets[0] + y * ib->pitches[0],
			   ia->width))
			return 1;
	for (y = 0; y < ia->height / 2; y++)
		if (memcmp(a + ia->offsets[1] + y * ia->pitches[1], b + ib->offsets[1] + y * ib->pitches[1],
			   ia->width))
			return 1;
	return 0;
}

int main(void)
{
	const unsigned int w = 720, h = 576;
	VAImageFormat fmt = { .fourcc = VA_FOURCC_NV12, .byte_order = VA_LSB_FIRST, .bits_per_pixel = 12 };
	VASurfaceAttrib attr = { .type = VASurfaceAttribPixelFormat, .flags = VA_SURFACE_ATTRIB_SETTABLE,
				 .value = { .type = VAGenericValueTypeInteger, .value.i = VA_FOURCC_NV12 } };
	VADRMPRIMESurfaceDescriptor desc;
	VAImage src, dst, derived;
	VASurfaceStatus status;
	VASurfaceAttrib *attrs;
	VASurfaceID surf;
	VAConfigID cfg;
	unsigned int n;
	uint8_t *ps, *pd, *pv;
	Display *x = XOpenDisplay(NULL);
	VADisplay dpy;
	int major, minor;
	VAStatus st;

	if (!x) {
		fprintf(stderr, "no X display\n");
		return 1;
	}
	dpy = vaGetDisplay(x);
	CHECK(vaInitialize(dpy, &major, &minor));
	printf("vendor: %s\n", vaQueryVendorString(dpy));

	CHECK(vaCreateConfig(dpy, VAProfileMPEG2Main, VAEntrypointVLD, NULL, 0, &cfg));
	CHECK(vaQuerySurfaceAttributes(dpy, cfg, NULL, &n));
	attrs = calloc(n, sizeof(*attrs));
	CHECK(vaQuerySurfaceAttributes(dpy, cfg, attrs, &n));
	printf("%u surface attributes\n", n);
	free(attrs);

	CHECK(vaCreateSurfaces(dpy, VA_RT_FORMAT_YUV420, w, h, &surf, 1, &attr, 1));
	CHECK(vaCreateImage(dpy, &fmt, w, h, &src));
	CHECK(vaCreateImage(dpy, &fmt, w, h, &dst));
	CHECK(vaMapBuffer(dpy, src.buf, (void **)&ps));
	fill(ps, &src, 1);
	CHECK(vaUnmapBuffer(dpy, src.buf));

	CHECK(vaPutImage(dpy, surf, src.image_id, 0, 0, w, h, 0, 0, w, h));
	CHECK(vaSyncSurface(dpy, surf));
	CHECK(vaQuerySurfaceStatus(dpy, surf, &status));
	if (status != VASurfaceReady) {
		fprintf(stderr, "surface not ready\n");
		return 1;
	}
	CHECK(vaGetImage(dpy, surf, 0, 0, w, h, dst.image_id));
	CHECK(vaDeriveImage(dpy, surf, &derived));
	CHECK(vaMapBuffer(dpy, src.buf, (void **)&ps));
	CHECK(vaMapBuffer(dpy, dst.buf, (void **)&pd));
	CHECK(vaMapBuffer(dpy, derived.buf, (void **)&pv));
	if (compare(ps, &src, pd, &dst) || compare(ps, &src, pv, &derived)) {
		fprintf(stderr, "image contents differ\n");
		return 1;
	}
	printf("put / get / derive: equal (derived pitch %u, chroma at %u)\n", derived.pitches[0],
	       derived.offsets[1]);
	/* a wrong size is refused */
	if (vaPutImage(dpy, surf, src.image_id, 0, 0, w, h, 0, 0, w / 2, h / 2) == VA_STATUS_SUCCESS) {
		fprintf(stderr, "scaling vaPutImage accepted\n");
		return 1;
	}
	CHECK(vaUnmapBuffer(dpy, src.buf));
	CHECK(vaUnmapBuffer(dpy, dst.buf));
	CHECK(vaUnmapBuffer(dpy, derived.buf));

	st = vaExportSurfaceHandle(dpy, surf, VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
				   VA_EXPORT_SURFACE_READ_ONLY | VA_EXPORT_SURFACE_COMPOSED_LAYERS, &desc);
	if (st == VA_STATUS_SUCCESS) {
		printf("export: fd %d size %u, %u layer(s), %u planes, pitch %u, chroma at %u\n",
		       desc.objects[0].fd, desc.objects[0].size, desc.num_layers, desc.layers[0].num_planes,
		       desc.layers[0].pitch[0], desc.layers[0].offset[1]);
		close(desc.objects[0].fd);
	} else {
		printf("export: %s\n", vaErrorStr(st));
		if (st != VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE)
			return 1;
	}

	CHECK(vaDestroyImage(dpy, derived.image_id));
	CHECK(vaDestroyImage(dpy, src.image_id));
	CHECK(vaDestroyImage(dpy, dst.image_id));
	CHECK(vaDestroySurfaces(dpy, &surf, 1));
	CHECK(vaDestroyConfig(dpy, cfg));
	CHECK(vaTerminate(dpy));
	XCloseDisplay(x);
	printf("ok\n");
	return 0;
}
