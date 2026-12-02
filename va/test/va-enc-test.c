// SPDX-License-Identifier: GPL-2.0
/*
 * spurs_drv_video encoding as a plain VA-API client, for what FFmpeg's
 * encoders do not use: interlaced H.264 (frames, or a picture per field) and
 * MPEG-2, both field orders. The fields show different times; the stream is
 * decoded with libavcodec, its field order, PSNR and the parity of every
 * coded field are checked.
 *   va-enc-test [-s WxH] [-n N] [-b KBIT] [-d DEPTH] [-x] h264|mpeg2 prog|frame|field tff|bff
 * DEPTH: pictures submitted before the oldest is waited for, 0 = none; -x: the
 * driver has to refuse the first picture.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <getopt.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <X11/Xlib.h>
#include <libavcodec/avcodec.h>
#include <va/va_x11.h>
#include <va/va_enc_h264.h>
#include <va/va_enc_mpeg2.h>

#define CHECK(x) do { VAStatus st_ = (x); if (st_) { \
	fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, #x, vaErrorStr(st_)); exit(1); } } while (0)

struct pic {
	VASurfaceID surf;
	VABufferID coded[2];
	uint8_t *src;		/* NV12, width x height */
};

static VADisplay dpy;
static VAContextID ctx;
static unsigned int width = 720, height = 576, frames = 30, depth = 8, kbit;
static int h264, interlaced, fields, bff, refuse;
static struct pic *pics;
static AVCodecContext *dec;
static AVCodecParserContext *parser;
static AVFrame *frame;
static unsigned int ndec, bad_order, bad_parity;
static double sum, worst = 99;

/* one line set of a moving picture at time t */
static void synth(uint8_t *b, unsigned int first, unsigned int step, unsigned int t)
{
	unsigned int x, y;

	for (y = first; y < height; y += step)
		for (x = 0; x < width; x++) {
			unsigned int bx = (x + width - 4 * t % width) % width;

			b[y * width + x] = bx < width / 4 && y > height / 4 && y < height / 2 ? 220 :
					   64 + ((x + t) / 16 + y / 16) % 2 * 48;
		}
	for (y = first; y < height / 2; y += step)
		for (x = 0; x < width / 2; x++) {
			b[(height + y) * width + 2 * x] = 128 + (int)(60 * sin((x + t) * 0.04));
			b[(height + y) * width + 2 * x + 1] = 128 + (int)(60 * cos((y + t) * 0.04));
		}
}

static void upload(const struct pic *p)
{
	VAImage img;
	unsigned int y;
	uint8_t *m;

	CHECK(vaDeriveImage(dpy, p->surf, &img));
	CHECK(vaMapBuffer(dpy, img.buf, (void **)&m));
	for (y = 0; y < height * 3 / 2; y++)
		memcpy(m + (y < height ? img.offsets[0] + y * img.pitches[0] :
			    img.offsets[1] + (y - height) * img.pitches[1]), p->src + y * width, width);
	CHECK(vaUnmapBuffer(dpy, img.buf));
	CHECK(vaDestroyImage(dpy, img.image_id));
}

static void compare(const AVFrame *f)
{
	const uint8_t *src;
	uint64_t sse = 0;
	unsigned int x, y;
	double p;

	if (ndec >= frames || f->width != (int)width || f->height != (int)height) {
		fprintf(stderr, "unexpected picture %u, %dx%d\n", ndec, f->width, f->height);
		exit(1);
	}
	src = pics[ndec++].src;
	if (!!(f->flags & AV_FRAME_FLAG_INTERLACED) != interlaced ||
	    (interlaced && !!(f->flags & AV_FRAME_FLAG_TOP_FIELD_FIRST) == bff))
		bad_order++;
	for (y = 0; y < height; y++)
		for (x = 0; x < width; x++) {
			int d = f->data[0][y * f->linesize[0] + x] - src[y * width + x];

			sse += d * d;
		}
	p = sse ? 10 * log10(255.0 * 255 * width * height / sse) : 99;
	sum += p;
	if (p < worst)
		worst = p;
}

static void decode(AVPacket *pkt)
{
	if (avcodec_send_packet(dec, pkt) < 0)
		fprintf(stderr, "libavcodec refused a packet\n");
	while (avcodec_receive_frame(dec, frame) >= 0) {
		compare(frame);
		av_frame_unref(frame);
	}
}

/* waits for a coded buffer, returns the parity libavcodec's parser sees */
static int collect(VABufferID buf, AVPacket *pkt)
{
	VACodedBufferSegment *s, *i;
	size_t n = pkt->size;
	uint8_t *out;
	int size;

	CHECK(vaSyncBuffer(dpy, buf, VA_TIMEOUT_INFINITE));
	CHECK(vaMapBuffer(dpy, buf, (void **)&s));
	for (i = s; i; i = i->next) {
		if (av_grow_packet(pkt, i->size) < 0)
			exit(1);
		memcpy(pkt->data + pkt->size - i->size, i->buf, i->size);
	}
	CHECK(vaUnmapBuffer(dpy, buf));
	av_parser_parse2(parser, dec, &out, &size, pkt->data + n, pkt->size - n, AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
	return parser->picture_structure;
}

static void finish(const struct pic *p)
{
	/* coded top field first in either display order */
	const int first = AV_PICTURE_STRUCTURE_TOP_FIELD;
	AVPacket *pkt = av_packet_alloc();
	int s = collect(p->coded[0], pkt);

	if (fields) {
		bad_parity += s != first;
		s = collect(p->coded[1], pkt);
		bad_parity += s != AV_PICTURE_STRUCTURE_TOP_FIELD + AV_PICTURE_STRUCTURE_BOTTOM_FIELD - first;
	}
	decode(pkt);
	av_packet_free(&pkt);
}

static void render(VABufferType type, void *data, unsigned int size)
{
	VABufferID b;

	CHECK(vaCreateBuffer(dpy, ctx, type, size, 1, data, &b));
	CHECK(vaRenderPicture(dpy, ctx, &b, 1));
	CHECK(vaDestroyBuffer(dpy, b));
}

static void end_picture(void)
{
	VAStatus st = vaEndPicture(dpy, ctx);

	if (refuse) {
		printf("%s %ux%u %s: %s %s\n", h264 ? "h264" : "mpeg2", width, height, bff ? "bff" : "tff",
		       vaErrorStr(st), st == VA_STATUS_ERROR_INVALID_PARAMETER ? "ok" : "FAIL");
		exit(st != VA_STATUS_ERROR_INVALID_PARAMETER);
	}
	CHECK(st);
}

static void submit_h264(const struct pic *p, unsigned int n, int second, VASurfaceID recon)
{
	VAEncSequenceParameterBufferH264 s = { .level_idc = 40, .intra_period = 15, .intra_idr_period = 15,
					       .ip_period = 1, .bits_per_second = kbit * 1000,
					       .max_num_ref_frames = 1, .picture_width_in_mbs = (width + 15) / 16 };
	VAEncPictureParameterBufferH264 q = { .coded_buf = p->coded[second] };
	VAEncSliceParameterBufferH264 l = { .slice_type = n % 15 || second ? 0 : 2 };
	const unsigned int align = interlaced ? 32 : 16, rows = (height + align - 1) / align * align;
	const int bottom = fields && second != bff;
	unsigned int i;

	s.picture_height_in_mbs = rows / 16;
	s.seq_fields.bits.chroma_format_idc = 1;
	s.seq_fields.bits.frame_mbs_only_flag = !interlaced;
	s.seq_fields.bits.direct_8x8_inference_flag = 1;
	s.frame_cropping_flag = 1;
	s.frame_crop_right_offset = (16 * s.picture_width_in_mbs - width) / 2;
	s.frame_crop_bottom_offset = (rows - height) / (interlaced ? 4 : 2);
	s.vui_parameters_present_flag = 1;
	s.vui_fields.bits.timing_info_present_flag = 1;
	s.num_units_in_tick = 1;
	s.time_scale = 50;
	q.CurrPic.picture_id = recon;
	q.CurrPic.TopFieldOrderCnt = 2 * (n % 15) + (interlaced && bff);
	q.CurrPic.BottomFieldOrderCnt = 2 * (n % 15) + (interlaced && !bff);
	if (fields)
		q.CurrPic.flags = bottom ? VA_PICTURE_H264_BOTTOM_FIELD : VA_PICTURE_H264_TOP_FIELD;
	for (i = 0; i < 16; i++) {
		q.ReferenceFrames[i].picture_id = VA_INVALID_ID;
		q.ReferenceFrames[i].flags = VA_PICTURE_H264_INVALID;
	}
	q.pic_fields.bits.idr_pic_flag = !(n % 15) && !second;
	q.pic_fields.bits.reference_pic_flag = 1;
	q.pic_fields.bits.entropy_coding_mode_flag = 1;
	l.num_macroblocks = s.picture_width_in_mbs * s.picture_height_in_mbs / (fields ? 2 : 1);
	CHECK(vaBeginPicture(dpy, ctx, p->surf));
	render(VAEncSequenceParameterBufferType, &s, sizeof(s));
	render(VAEncPictureParameterBufferType, &q, sizeof(q));
	render(VAEncSliceParameterBufferType, &l, sizeof(l));
	end_picture();
}

static void submit_mpeg2(const struct pic *p, unsigned int n, VASurfaceID recon)
{
	VAEncSequenceParameterBufferMPEG2 s = { .intra_period = 15, .ip_period = 1, .picture_width = width,
						.picture_height = height, .bits_per_second = kbit * 1000,
						.frame_rate = 25, .aspect_ratio_information = 1 };
	VAEncPictureParameterBufferMPEG2 q = { .coded_buf = p->coded[0], .reconstructed_picture = recon,
					       .temporal_reference = n % 15 };
	VAEncSliceParameterBufferMPEG2 l = { .num_macroblocks = width / 16 };

	s.sequence_extension.bits.progressive_sequence = !interlaced;
	s.sequence_extension.bits.chroma_format = 1;
	q.forward_reference_picture = q.backward_reference_picture = VA_INVALID_ID;
	q.picture_type = n % 15 ? VAEncPictureTypePredictive : VAEncPictureTypeIntra;
	q.picture_coding_extension.bits.picture_structure = 3;
	q.picture_coding_extension.bits.top_field_first = interlaced && !bff;
	q.picture_coding_extension.bits.progressive_frame = !interlaced;
	CHECK(vaBeginPicture(dpy, ctx, p->surf));
	render(VAEncSequenceParameterBufferType, &s, sizeof(s));
	render(VAEncPictureParameterBufferType, &q, sizeof(q));
	render(VAEncSliceParameterBufferType, &l, sizeof(l));
	end_picture();
}

int main(int argc, char **argv)
{
	VAConfigAttrib attr[3] = { { .type = VAConfigAttribRTFormat }, { .type = VAConfigAttribRateControl },
				   { .type = VAConfigAttribEncInterlaced } };
	VAProfile profile;
	VASurfaceID recon;
	VAConfigID cfg;
	unsigned int n, done = 0, want;
	const AVCodec *codec;
	Display *x;
	int opt, major, minor, ok;

	while ((opt = getopt(argc, argv, "s:n:b:d:x")) != -1) {
		if (opt == 's' && sscanf(optarg, "%ux%u", &width, &height) == 2)
			continue;
		else if (opt == 'n')
			frames = atoi(optarg);
		else if (opt == 'b')
			kbit = atoi(optarg);
		else if (opt == 'd')
			depth = atoi(optarg);
		else if (opt == 'x')
			refuse = 1;
		else
			optind = argc;
	}
	if (optind + 3 != argc) {
		fprintf(stderr, "usage: va-enc-test [-s WxH] [-n N] [-b KBIT] [-d DEPTH] [-x] h264|mpeg2 "
			"prog|frame|field tff|bff\n");
		return 2;
	}
	h264 = !strcmp(argv[optind], "h264");
	interlaced = strcmp(argv[optind + 1], "prog") != 0;
	fields = h264 && !strcmp(argv[optind + 1], "field");
	bff = interlaced && !strcmp(argv[optind + 2], "bff");
	if (!kbit)
		kbit = width * height / 80;

	x = XOpenDisplay(NULL);
	if (!x) {
		fprintf(stderr, "no X display\n");
		return 1;
	}
	dpy = vaGetDisplay(x);
	CHECK(vaInitialize(dpy, &major, &minor));
	profile = h264 ? VAProfileH264High : VAProfileMPEG2Main;
	CHECK(vaGetConfigAttributes(dpy, profile, VAEntrypointEncSlice, attr, 3));
	want = !interlaced ? VA_ENC_INTERLACED_NONE : h264 ? VA_ENC_INTERLACED_FIELD : VA_ENC_INTERLACED_FRAME;
	if (attr[2].value == VA_ATTRIB_NOT_SUPPORTED || (attr[2].value & want) != want) {
		fprintf(stderr, "interlaced coding not supported: %x\n", attr[2].value);
		return 1;
	}
	attr[0].value = VA_RT_FORMAT_YUV420;
	attr[1].value = VA_RC_CBR;
	attr[2].value = want;
	CHECK(vaCreateConfig(dpy, profile, VAEntrypointEncSlice, attr, 3, &cfg));
	CHECK(vaCreateSurfaces(dpy, VA_RT_FORMAT_YUV420, width, height, &recon, 1, NULL, 0));
	CHECK(vaCreateContext(dpy, cfg, width, height, VA_PROGRESSIVE, &recon, 1, &ctx));

	codec = avcodec_find_decoder(h264 ? AV_CODEC_ID_H264 : AV_CODEC_ID_MPEG2VIDEO);
	dec = avcodec_alloc_context3(codec);
	parser = av_parser_init(codec->id);
	frame = av_frame_alloc();
	dec->thread_count = 1;
	if (!parser || avcodec_open2(dec, codec, NULL) < 0)
		return 1;
	parser->flags |= PARSER_FLAG_COMPLETE_FRAMES;

	pics = calloc(frames, sizeof(*pics));
	for (n = 0; n < frames; n++) {
		struct pic *p = &pics[n];
		int i;

		p->src = malloc(width * height * 3 / 2);
		synth(p->src, 0, interlaced ? 2 : 1, 2 * n + bff);
		if (interlaced)
			synth(p->src, 1, 2, 2 * n + !bff);
		CHECK(vaCreateSurfaces(dpy, VA_RT_FORMAT_YUV420, width, height, &p->surf, 1, NULL, 0));
		for (i = 0; i <= fields; i++)
			CHECK(vaCreateBuffer(dpy, ctx, VAEncCodedBufferType, width * height * 3 / 2, 1, NULL,
					     &p->coded[i]));
		upload(p);
		if (h264)
			submit_h264(p, n, 0, recon);
		else
			submit_mpeg2(p, n, recon);
		if (fields && !depth)	/* the first field complete before the second is given */
			CHECK(vaSyncBuffer(dpy, p->coded[0], VA_TIMEOUT_INFINITE));
		if (fields)
			submit_h264(p, n, 1, recon);
		while (n + 1 - done > depth)
			finish(&pics[done++]);
	}
	while (done < frames)
		finish(&pics[done++]);
	decode(NULL);

	ok = ndec == frames && !bad_order && !bad_parity && sum / frames >= 30;
	printf("%s %ux%u %s %s depth %u: %u/%u pictures, PSNR y %.2f dB (worst %.2f), %u wrong field order, "
	       "%u wrong field parity %s\n", argv[optind], width, height, argv[optind + 1], argv[optind + 2], depth,
	       ndec, frames, ndec ? sum / ndec : 0, worst, bad_order, bad_parity, ok ? "ok" : "FAIL");
	for (n = 0; n < frames; n++) {
		vaDestroyBuffer(dpy, pics[n].coded[0]);
		if (fields)
			vaDestroyBuffer(dpy, pics[n].coded[1]);
		vaDestroySurfaces(dpy, &pics[n].surf, 1);
		free(pics[n].src);
	}
	free(pics);
	av_frame_free(&frame);
	av_parser_close(parser);
	avcodec_free_context(&dec);
	vaDestroyContext(dpy, ctx);
	vaDestroySurfaces(dpy, &recon, 1);
	vaDestroyConfig(dpy, cfg);
	vaTerminate(dpy);
	XCloseDisplay(x);
	return !ok;
}
