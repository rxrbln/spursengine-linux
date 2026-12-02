// SPDX-License-Identifier: GPL-2.0
/*
 * Encode pictures on the SpursEngine, decode the stream with libavcodec and
 * report per-picture PSNR against the input, sizes and the bit rate.
 *   spurs-venc-test [options] h264|mpeg2
 * Input: raw I420 (-i file, "-" for stdin, e.g. from ffmpeg -f lavfi) or
 * built-in moving test pictures.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <getopt.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <libavcodec/avcodec.h>

#include "spurs_venc.h"

struct pic {
	int64_t pts;
	uint8_t *buf;		/* I420, width x height */
};

static struct spurs_venc_config cfg;
static struct spurs_venc *enc;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct pic *pics;
static unsigned int npics, pics_alloc;
static AVCodecContext *dec;
static AVFrame *frame;
static FILE *out;
static int verbose, nodecode;
static unsigned int npackets, ndecoded, nmatched, ntypes[3];
static uint64_t total_bytes;
static double sum_psnr[3], min_psnr = 1e9;

static double psnr(const uint8_t *a, size_t ap, const uint8_t *b, size_t bp, unsigned int w, unsigned int h)
{
	uint64_t sse = 0;
	unsigned int x, y;

	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++) {
			int d = a[y * ap + x] - b[y * bp + x];

			sse += d * d;
		}
	if (!sse)
		return 99.0;
	return 10.0 * log10(255.0 * 255.0 * w * h / (double)sse);
}

/* lock held: the input picture with this pts, removed */
static uint8_t *take_pic(int64_t pts)
{
	unsigned int i;
	uint8_t *b;

	for (i = 0; i < npics && pics[i].pts != pts; i++)
		;
	if (i == npics)
		return NULL;
	b = pics[i].buf;
	pics[i] = pics[--npics];
	return b;
}

static void compare(const AVFrame *f)
{
	unsigned int w = cfg.width, h = cfg.height;
	uint8_t *ref;
	double p[3];

	pthread_mutex_lock(&lock);
	ref = take_pic(f->pts);
	pthread_mutex_unlock(&lock);
	ndecoded++;
	if (!ref) {
		fprintf(stderr, "decoded picture pts %lld: no input\n", (long long)f->pts);
		return;
	}
	if ((unsigned int)f->width != w || (unsigned int)f->height != h || f->format != AV_PIX_FMT_YUV420P) {
		fprintf(stderr, "decoded picture %dx%d format %d, expected %ux%u yuv420p\n", f->width, f->height,
			f->format, w, h);
		free(ref);
		return;
	}
	p[0] = psnr(f->data[0], f->linesize[0], ref, w, w, h);
	p[1] = psnr(f->data[1], f->linesize[1], ref + w * h, w / 2, w / 2, h / 2);
	p[2] = psnr(f->data[2], f->linesize[2], ref + w * h * 5 / 4, w / 2, w / 2, h / 2);
	free(ref);
	nmatched++;
	sum_psnr[0] += p[0];
	sum_psnr[1] += p[1];
	sum_psnr[2] += p[2];
	if (p[0] < min_psnr)
		min_psnr = p[0];
	if (verbose)
		printf("  display pts %lld: PSNR Y %.2f U %.2f V %.2f dB\n", (long long)f->pts, p[0], p[1], p[2]);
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

static void *rx(void *arg)
{
	struct spurs_venc_packet p;
	AVPacket *pkt = av_packet_alloc();
	int ret;

	(void)arg;
	while ((ret = spurs_venc_get_packet(enc, 30000, &p)) == 0) {
		npackets++;
		total_bytes += p.size;
		ntypes[p.type == 'I' ? 0 : p.type == 'P' ? 1 : 2]++;
		if (verbose) {
			unsigned int i;

			printf("packet %u: picture %u %c%s pts %lld dts %lld, %zu bytes, completion", npackets - 1,
			       p.number, p.type ? p.type : '?', p.keyframe ? " key" : "", (long long)p.pts,
			       (long long)p.dts, p.size);
			for (i = 0; i < 16; i++)
				printf(" %x", p.completion[i]);
			printf("\n");
		}
		if (out && p.size)
			fwrite(p.data, 1, p.size, out);
		if (p.size && !nodecode) {
			if (av_new_packet(pkt, p.size) == 0) {
				memcpy(pkt->data, p.data, p.size);
				pkt->pts = p.pts;
				pkt->dts = p.dts;
				decode(pkt);
				av_packet_unref(pkt);
			}
		}
		spurs_venc_packet_free(&p);
	}
	if (ret < 0)
		fprintf(stderr, "get packet: %s\n", spurs_strerror(ret));
	decode(NULL);
	av_packet_free(&pkt);
	return NULL;
}

/* moving test picture: gradients, a moving box, fine detail, colour bars */
static void synth(uint8_t *b, unsigned int w, unsigned int h, unsigned int t)
{
	uint8_t *u = b + w * h, *v = u + w * h / 4;
	unsigned int x, y;

	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++) {
			unsigned int bx = (x + 3 * t) % w, by = (y + t) % h, val;

			if (bx >= w / 4 && bx < w / 2 && by >= h / 4 && by < h / 2)
				val = 235 - ((x ^ y) & 31);
			else if (y < h / 8)
				val = 16 + (219 * x) / w;
			else
				val = 64 + ((x / 8 + y / 8 + t / 4) & 1) * 64 + (((x + 2 * t) * (y + t)) >> 6 & 31);
			b[y * w + x] = val;
		}
	for (y = 0; y < h / 2; y++)
		for (x = 0; x < w / 2; x++) {
			u[y * w / 2 + x] = 128 + (int)(100 * sin((x + t) * 0.05));
			v[y * w / 2 + x] = 128 + (int)(100 * cos((y + t) * 0.07));
		}
}

static void usage(void)
{
	fprintf(stderr,
		"usage: spurs-venc-test [options] h264|mpeg2\n"
		"  -s WxH        picture size (352x288)\n"
		"  -r N[/D]      picture rate (25)\n"
		"  -n N          pictures (50)\n"
		"  -i FILE       raw I420 input, - for stdin (default: built-in test pictures)\n"
		"  -o FILE       write the elementary stream\n"
		"  -b KBIT       average bit rate (0 = library default)\n"
		"  -m KBIT       VBR: maximum bit rate (implies VBR)\n"
		"  -g N          GOP length (15)\n"
		"  -B N          B pictures (2)\n"
		"  -p IDC        H.264 profile_idc (100)\n"
		"  -l IDC        level (0 = auto)\n"
		"  -c            H.264 CAVLC\n"
		"  -I            interlaced (-I -I bottom field first)\n"
		"  -N            NV12 input to the card (converted here)\n"
		"  -P DB         fail when the average luma PSNR is below DB\n"
		"  -S N          N streams of -n pictures each, one encoder open\n"
		"  -O KB         card output ring size\n"
		"  -Q N          card input slots\n"
		"  -D            throughput: no decoding, eight input pictures reused\n"
		"  -v            per-picture output\n");
	exit(2);
}

int main(int argc, char **argv)
{
	const char *in_name = NULL, *out_name = NULL;
	unsigned int frames = 50, streams = 1, total = 0, n, w, h;
	double min_avg = 0;
	struct spurs *s;
	struct timespec t0, t1;
	uint32_t reply[17];
	pthread_t th;
	uint8_t *buf, *nv, *ring[8] = { 0 };
	FILE *in = NULL;
	int opt, ret, nv12 = 0, ok;

	cfg.width = 352;
	cfg.height = 288;
	cfg.fps_num = 25;
	cfg.fps_den = 1;
	cfg.gop = 15;
	cfg.bframes = 2;
	while ((opt = getopt(argc, argv, "s:r:n:i:o:b:m:g:B:p:l:cINP:vDS:O:Q:")) != -1) {
		switch (opt) {
		case 's':
			if (sscanf(optarg, "%ux%u", &cfg.width, &cfg.height) != 2)
				usage();
			break;
		case 'r':
			if (sscanf(optarg, "%u/%u", &cfg.fps_num, &cfg.fps_den) < 1)
				usage();
			if (!strchr(optarg, '/'))
				cfg.fps_den = 1;
			break;
		case 'n': frames = atoi(optarg); break;
		case 'i': in_name = optarg; break;
		case 'o': out_name = optarg; break;
		case 'b': cfg.bitrate = atoi(optarg); break;
		case 'm': cfg.max_bitrate = atoi(optarg); cfg.vbr = 1; break;
		case 'g': cfg.gop = atoi(optarg); break;
		case 'B': cfg.bframes = atoi(optarg); break;
		case 'p': cfg.profile = atoi(optarg); break;
		case 'l': cfg.level = atoi(optarg); break;
		case 'c': cfg.cavlc = 1; break;
		case 'I': cfg.bottom_field_first = cfg.interlaced; cfg.interlaced = 1; break;
		case 'N': nv12 = 1; break;
		case 'P': min_avg = atof(optarg); break;
		case 'v': verbose = 1; break;
		case 'D': nodecode = 1; break;
		case 'S': streams = atoi(optarg); break;
		case 'O': cfg.output_size = atoi(optarg) * 1024; break;
		case 'Q': cfg.slots = atoi(optarg); break;
		default: usage();
		}
	}
	if (optind + 1 != argc)
		usage();
	cfg.codec = !strcmp(argv[optind], "h264") ? SPURS_VENC_H264 : !strcmp(argv[optind], "mpeg2") ?
		    SPURS_VENC_MPEG2 : 0;
	if (!cfg.codec)
		usage();
	cfg.format = nv12 ? SPURS_VENC_NV12 : SPURS_VENC_I420;
	w = cfg.width;
	h = cfg.height;
	if (in_name) {
		in = strcmp(in_name, "-") ? fopen(in_name, "rb") : stdin;
		if (!in) {
			perror(in_name);
			return 1;
		}
	}
	if (out_name && !(out = fopen(out_name, "wb"))) {
		perror(out_name);
		return 1;
	}

	s = spurs_open(0);
	if (!s) {
		perror("spurs_open");
		return 1;
	}
	ret = spurs_venc_open(s, &cfg, &enc);
	if (ret) {
		fprintf(stderr, "encoder open: %s\n", spurs_strerror(ret));
		return 1;
	}
	spurs_venc_service_info(enc, reply);
	printf("encoder service:");
	for (n = 0; n < 17; n++)
		printf(" %x", reply[n]);
	printf("\n");
	for (n = 0; nodecode && n < 8; n++) {
		ring[n] = malloc(w * h * 3 / 2);
		if (!in)
			synth(ring[n], w, h, n);
	}
	frame = av_frame_alloc();
	nv = nv12 ? malloc(w * h / 2) : NULL;
	clock_gettime(CLOCK_MONOTONIC, &t0);

	/* each stream: a fresh libavcodec decoder, the encoder restarts after the end */
	for (n = 0; streams-- && n == total; ) {
		const AVCodec *codec = avcodec_find_decoder(cfg.codec == SPURS_VENC_H264 ? AV_CODEC_ID_H264 :
							    AV_CODEC_ID_MPEG2VIDEO);
		unsigned int end = n + frames;

		dec = avcodec_alloc_context3(codec);
		dec->thread_count = 1;
		if (avcodec_open2(dec, codec, NULL) < 0)
			return 1;
		pthread_create(&th, NULL, rx, NULL);
		for (; n < end; n++) {
			struct spurs_venc_frame f;

			buf = nodecode ? ring[n % 8] : malloc(w * h * 3 / 2);
			if (in) {
				if (fread(buf, 1, w * h * 3 / 2, in) != w * h * 3 / 2) {
					if (!nodecode)
						free(buf);
					break;
				}
			} else if (!nodecode) {
				synth(buf, w, h, n);
			}
			memset(&f, 0, sizeof(f));
			f.data[0] = buf;
			f.pitch[0] = w;
			if (nv12) {
				unsigned int i;

				for (i = 0; i < w * h / 4; i++) {
					nv[2 * i] = buf[w * h + i];
					nv[2 * i + 1] = buf[w * h * 5 / 4 + i];
				}
				f.data[1] = nv;
				f.pitch[1] = w;
			} else {
				f.data[1] = buf + w * h;
				f.data[2] = buf + w * h * 5 / 4;
				f.pitch[1] = f.pitch[2] = w / 2;
			}
			f.pts = n;
			if (!nodecode) {
				pthread_mutex_lock(&lock);
				if (npics == pics_alloc) {
					pics_alloc = pics_alloc ? 2 * pics_alloc : 16;
					pics = realloc(pics, pics_alloc * sizeof(*pics));
				}
				pics[npics].pts = n;
				pics[npics++].buf = buf;
				pthread_mutex_unlock(&lock);
			}
			ret = spurs_venc_encode(enc, &f);
			if (ret) {
				fprintf(stderr, "encode: %s\n", spurs_strerror(ret));
				break;
			}
		}
		total = n;
		spurs_venc_flush(enc);
		pthread_join(th, NULL);
		avcodec_free_context(&dec);
		if (n < end)
			break;
	}
	frames = total;
	clock_gettime(CLOCK_MONOTONIC, &t1);

	{
		double secs = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9;
		double kbit = frames ? total_bytes * 8.0 * cfg.fps_num / cfg.fps_den / frames / 1000 : 0;
		uint64_t st;
		unsigned int nst = spurs_venc_status(enc, &st);

		printf("%s %ux%u: %u pictures, %u packets (I %u P %u B %u), %llu bytes, %.0f kbit/s, firmware %llx\n",
		       argv[optind], w, h, frames, npackets, ntypes[0], ntypes[1], ntypes[2],
		       (unsigned long long)total_bytes, kbit, (unsigned long long)spurs_venc_version(enc));
		printf("decoded %u, compared %u: average PSNR Y %.2f U %.2f V %.2f dB, minimum Y %.2f dB; %.2f s, "
		       "%.1f pictures/s; %u status messages", ndecoded, nmatched,
		       nmatched ? sum_psnr[0] / nmatched : 0, nmatched ? sum_psnr[1] / nmatched : 0,
		       nmatched ? sum_psnr[2] / nmatched : 0, nmatched ? min_psnr : 0, secs, frames / secs, nst);
		if (nst)
			printf(" (last %llx)", (unsigned long long)st);
		printf("\n");
	}
	ok = frames && (nodecode ? npackets == frames :
			nmatched == frames && (!min_avg || sum_psnr[0] / nmatched >= min_avg));
	for (n = 0; n < 8; n++)
		free(ring[n]);
	spurs_venc_close(enc);
	spurs_close(s);
	if (out)
		fclose(out);
	if (in && in != stdin)
		fclose(in);
	while (npics)
		free(pics[--npics].buf);
	free(pics);
	free(nv);
	av_frame_free(&frame);
	return ok ? 0 : 1;
}
