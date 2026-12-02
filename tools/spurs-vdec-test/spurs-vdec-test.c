// SPDX-License-Identifier: GPL-2.0
/*
 * Decode an MPEG-2, H.264 or VC-1 AP elementary stream on the SpursEngine (or the
 * simulator, SPURS_SIM=...) and compare every picture with libavcodec.
 *   spurs-vdec-test [-o out.nv12] h264|mpeg2|vc1 stream
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <libavcodec/avcodec.h>
#include <libavutil/md5.h>

#include "spurs_vdec.h"

struct ref {
	int64_t pts;
	uint8_t md5[16];
	uint8_t *nv12;		/* packed visible area, for the MPEG-2 tolerance check */
	size_t size;
};

static struct ref *refs;
static unsigned int nrefs, refs_alloc;
/* the card can be ahead of libavcodec: rx waits for the reference picture */
static pthread_mutex_t refs_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t refs_cond = PTHREAD_COND_INITIALIZER;
static int sw_done;
static struct spurs_vdec *dec;
static FILE *out;
static unsigned int hw_pics, hw_ok, hw_close, hw_bad, hw_lost;
static int is_mpeg2, max_diff;
static double min_psnr = 99;

static void md5_nv12(uint8_t md5[16], const uint8_t *y, size_t yp, const uint8_t *uv, size_t uvp,
		     unsigned int w, unsigned int h)
{
	struct AVMD5 *m = av_md5_alloc();
	unsigned int i;

	av_md5_init(m);
	for (i = 0; i < h; i++)
		av_md5_update(m, y + i * yp, w);
	for (i = 0; i < (h + 1) / 2; i++)
		av_md5_update(m, uv + i * uvp, 2 * ((w + 1) / 2));
	av_md5_final(m, md5);
	av_free(m);
}

/* reference picture: the visible area in NV12 */
static void ref_frame(const AVFrame *f)
{
	unsigned int w = f->width, h = f->height, cw = (w + 1) / 2, ch = (h + 1) / 2, i, j;
	uint8_t *uv = malloc(2 * cw * ch);
	struct ref ref, *r = &ref;

	for (i = 0; i < ch; i++)
		for (j = 0; j < cw; j++) {
			uv[i * 2 * cw + 2 * j] = f->data[1][i * f->linesize[1] + j];
			uv[i * 2 * cw + 2 * j + 1] = f->data[2][i * f->linesize[2] + j];
		}
	r->pts = f->pts;
	md5_nv12(r->md5, f->data[0], f->linesize[0], uv, 2 * cw, w, h);
	r->size = (size_t)w * h + 2 * cw * ch;
	r->nv12 = NULL;
	if (is_mpeg2 && (r->nv12 = malloc(r->size))) {
		for (i = 0; i < h; i++)
			memcpy(r->nv12 + i * w, f->data[0] + i * f->linesize[0], w);
		memcpy(r->nv12 + (size_t)w * h, uv, 2 * cw * ch);
	}
	free(uv);
	pthread_mutex_lock(&refs_lock);
	if (nrefs == refs_alloc) {
		refs_alloc = refs_alloc ? 2 * refs_alloc : 64;
		refs = realloc(refs, refs_alloc * sizeof(*refs));
	}
	refs[nrefs++] = ref;
	pthread_cond_broadcast(&refs_cond);
	pthread_mutex_unlock(&refs_lock);
}

static void sw_finished(void)
{
	pthread_mutex_lock(&refs_lock);
	sw_done = 1;
	pthread_cond_broadcast(&refs_cond);
	pthread_mutex_unlock(&refs_lock);
}

/* the reference picture with this PTS, once libavcodec has output it */
static int find_ref(int64_t pts, struct ref *r)
{
	unsigned int i;
	int found = 0;

	pthread_mutex_lock(&refs_lock);
	for (;;) {
		for (i = 0; i < nrefs && refs[i].pts != pts; i++)
			;
		if (i < nrefs || sw_done)
			break;
		pthread_cond_wait(&refs_cond, &refs_lock);
	}
	if (i < nrefs) {
		*r = refs[i];
		found = 1;
	}
	pthread_mutex_unlock(&refs_lock);
	return found;
}

static void sw_decode(AVCodecContext *c, AVPacket *pkt, AVFrame *f)
{
	avcodec_send_packet(c, pkt);
	while (avcodec_receive_frame(c, f) >= 0) {
		ref_frame(f);
		av_frame_unref(f);
	}
}

/* MPEG-2 fixes no IDCT: decoders may differ slightly (IEEE 1180 accuracy) */
static int within_idct_tolerance(const uint8_t *a, const uint8_t *b, size_t n)
{
	double mse = 0, psnr;
	int d, m = 0;
	size_t k;

	for (k = 0; k < n; k++) {
		d = abs(a[k] - b[k]);
		m = d > m ? d : m;
		mse += d * d;
	}
	psnr = 10 * log10(255.0 * 255 * n / mse);
	max_diff = m > max_diff ? m : max_diff;
	min_psnr = psnr < min_psnr ? psnr : min_psnr;
	return psnr >= 50;
}

static void *rx(void *arg)
{
	struct spurs_vdec_picture p;
	uint8_t *buf = NULL;
	size_t size = 0;
	int ret;

	(void)arg;
	while ((ret = spurs_vdec_get_picture(dec, 60000, &p)) == 0) {
		size_t y = (size_t)p.width * p.height, need = y + 2 * ((p.width + 1) / 2) * ((p.height + 1) / 2);
		uint8_t md5[16];
		struct ref r;
		int found;

		hw_pics++;
		if (p.slot == ~0u) {
			hw_lost++;
			continue;
		}
		if (need > size) {
			buf = realloc(buf, need);
			size = need;
		}
		ret = spurs_vdec_read_picture(dec, &p, buf, p.width, buf + y, 2 * ((p.width + 1) / 2));
		spurs_vdec_release_picture(dec, &p);
		if (ret) {
			fprintf(stderr, "read picture: %s\n", spurs_strerror(ret));
			break;
		}
		if (out)
			fwrite(buf, 1, need, out);
		md5_nv12(md5, buf, p.width, buf + y, 2 * ((p.width + 1) / 2), p.width, p.height);
		found = find_ref(p.pts, &r);
		if (found && !memcmp(md5, r.md5, 16)) {
			hw_ok++;
		} else if (found && r.nv12 && r.size == need && within_idct_tolerance(buf, r.nv12, need)) {
			hw_close++;
		} else {
			hw_bad++;
			fprintf(stderr, "picture pts %llu %ux%u: %s\n", (unsigned long long)p.pts, p.width,
				p.height, found ? "differs" : "no reference");
		}
	}
	if (ret < 0)
		fprintf(stderr, "get picture: %s\n", spurs_strerror(ret));
	free(buf);
	return NULL;
}

/* libavcodec takes the first sequence header and entry point as extradata, the card in band */
static int vc1_extradata(AVCodecContext *c, const uint8_t *data, size_t len)
{
	size_t i;

	for (i = 0; i + 4 <= len; i++)
		if (!data[i] && !data[i + 1] && data[i + 2] == 1 && data[i + 3] == 0x0d)
			break;
	if (i < 4 || i + 4 > len || data[0] || data[1] || data[2] != 1 || data[3] != 0x0f) {
		fprintf(stderr, "no VC-1 Advanced Profile sequence header in front\n");
		return -1;
	}
	c->extradata = av_mallocz(i + AV_INPUT_BUFFER_PADDING_SIZE);
	if (!c->extradata)
		return -1;
	memcpy(c->extradata, data, i);
	c->extradata_size = i;
	return 0;
}

/* the first access unit gives the size: the card decoder needs no more */
static int open_dec(struct spurs *s, struct spurs_vdec_config *cfg, const AVCodecParserContext *parser,
		    pthread_t *th, struct timespec *t0)
{
	int ret;

	cfg->max_width = parser->coded_width ? parser->coded_width : parser->width;
	cfg->max_height = parser->coded_height ? parser->coded_height : parser->height;
	ret = spurs_vdec_open(s, cfg, &dec);
	if (ret) {
		fprintf(stderr, "decoder open: %s\n", spurs_strerror(ret));
		return ret;
	}
	pthread_create(th, NULL, rx, NULL);
	clock_gettime(CLOCK_MONOTONIC, t0);
	return 0;
}

int main(int argc, char **argv)
{
	struct spurs_vdec_config cfg = { 0 };
	const AVCodec *codec;
	AVCodecParserContext *parser;
	AVCodecContext *c;
	AVPacket *pkt;
	AVFrame *f;
	struct spurs *s;
	struct timespec t0, t1;
	pthread_t th;
	uint8_t *data;
	size_t len, off = 0;
	int a = 1, ret, n = 0;
	FILE *in;

	if (argc > 3 && !strcmp(argv[1], "-o")) {
		out = fopen(argv[2], "wb");
		a = 3;
	}
	if (argc != a + 2) {
		fprintf(stderr, "usage: spurs-vdec-test [-o out.nv12] h264|mpeg2|vc1 stream\n");
		return 2;
	}
	cfg.codec = !strcmp(argv[a], "h264") ? SPURS_VDEC_H264 :
		    !strcmp(argv[a], "vc1") ? SPURS_VDEC_VC1 : SPURS_VDEC_MPEG2;
	is_mpeg2 = cfg.codec == SPURS_VDEC_MPEG2;
	in = fopen(argv[a + 1], "rb");
	if (!in) {
		perror(argv[a + 1]);
		return 1;
	}
	fseek(in, 0, SEEK_END);
	len = ftell(in);
	fseek(in, 0, SEEK_SET);
	data = malloc(len + AV_INPUT_BUFFER_PADDING_SIZE);
	if (fread(data, 1, len, in) != len)
		return 1;
	fclose(in);
	memset(data + len, 0, AV_INPUT_BUFFER_PADDING_SIZE);

	codec = avcodec_find_decoder(cfg.codec == SPURS_VDEC_H264 ? AV_CODEC_ID_H264 :
				     cfg.codec == SPURS_VDEC_VC1 ? AV_CODEC_ID_VC1 : AV_CODEC_ID_MPEG2VIDEO);
	parser = av_parser_init(codec->id);
	c = avcodec_alloc_context3(codec);
	c->thread_count = 1;
	if (cfg.codec == SPURS_VDEC_VC1 && vc1_extradata(c, data, len))
		return 1;
	if (avcodec_open2(c, codec, NULL) < 0)
		return 1;
	pkt = av_packet_alloc();
	f = av_frame_alloc();

	s = spurs_open(0);
	if (!s) {
		perror("spurs_open");
		return 1;
	}

	while (off < len) {
		uint8_t *au;
		int au_size, used = av_parser_parse2(parser, c, &au, &au_size, data + off, len - off,
						     AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);

		off += used;
		if (!au_size)
			continue;
		if (!dec && open_dec(s, &cfg, parser, &th, &t0))
			return 1;
		pkt->data = au;
		pkt->size = au_size;
		pkt->pts = n;
		sw_decode(c, pkt, f);
		ret = spurs_vdec_feed(dec, au, au_size, n++, 1);
		if (ret) {
			fprintf(stderr, "feed: %s\n", spurs_strerror(ret));
			break;
		}
	}
	{	/* the parser holds the last access unit */
		uint8_t *au;
		int au_size;

		av_parser_parse2(parser, c, &au, &au_size, NULL, 0, AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
		if (au_size) {
			if (!dec && open_dec(s, &cfg, parser, &th, &t0))
				return 1;
			pkt->data = au;
			pkt->size = au_size;
			pkt->pts = n;
			sw_decode(c, pkt, f);
			spurs_vdec_feed(dec, au, au_size, n++, 1);
		}
	}
	if (!dec) {
		fprintf(stderr, "no access unit in the stream\n");
		return 1;
	}
	sw_decode(c, NULL, f);
	sw_finished();
	spurs_vdec_flush(dec);
	pthread_join(th, NULL);
	clock_gettime(CLOCK_MONOTONIC, &t1);

	printf("%d access units, %u reference pictures, %u card pictures: %u identical, %u different, %u lost, "
	       "%.2f s\n", n, nrefs, hw_pics, hw_ok, hw_bad, hw_lost,
	       (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9);
	if (hw_close)
		printf("%u within MPEG-2 IDCT tolerance: max difference %d, min PSNR %.1f dB\n", hw_close, max_diff,
		       min_psnr);
	spurs_vdec_close(dec);
	spurs_close(s);
	if (out)
		fclose(out);
	av_parser_close(parser);
	avcodec_free_context(&c);
	av_packet_free(&pkt);
	av_frame_free(&f);
	free(data);
	for (unsigned int k = 0; k < nrefs; k++)
		free(refs[k].nv12);
	free(refs);
	return hw_ok + hw_close == nrefs && !hw_bad && hw_pics == nrefs ? 0 : 1;
}
