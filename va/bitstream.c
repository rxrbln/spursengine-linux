// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine VA-API driver: the stream headers rebuilt from VA-API state.
 *
 * The hardware decoders parse the bitstream themselves, VA-API passes the
 * parsed headers: H.264 SPS / PPS and MPEG-2 sequence / picture headers are
 * written again from them (after the PS3 Mesa nv30 SPE decoder).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <stdlib.h>
#include <string.h>

#include "bitstream.h"

void bytes_put(struct bytes *b, const void *data, size_t n)
{
	if (b->err)
		return;
	if (b->n + n > b->alloc) {
		size_t a = b->alloc ? 2 * b->alloc : 4096;
		uint8_t *p;

		while (a < b->n + n)
			a *= 2;
		p = realloc(b->p, a);
		if (!p) {
			b->err = 1;
			return;
		}
		b->p = p;
		b->alloc = a;
	}
	if (n)
		memcpy(b->p + b->n, data, n);
	b->n += n;
}

void bytes_copy(struct bytes *dst, const struct bytes *src)
{
	dst->n = 0;
	dst->err = 0;
	bytes_put(dst, src->p, src->n);
}

int bytes_equal(const struct bytes *a, const struct bytes *b)
{
	return a->n == b->n && (!a->n || !memcmp(a->p, b->p, a->n));
}

void bytes_free(struct bytes *b)
{
	free(b->p);
	memset(b, 0, sizeof(*b));
}

struct bitw {
	struct bytes b;
	unsigned int bit;	/* in the last byte */
};

static void put_bits(struct bitw *w, unsigned int n, uint32_t v)
{
	static const uint8_t zero;

	while (n--) {
		if (!w->bit)
			bytes_put(&w->b, &zero, 1);
		if (w->b.err)
			return;
		if ((v >> n) & 1)
			w->b.p[w->b.n - 1] |= 0x80 >> w->bit;
		w->bit = (w->bit + 1) & 7;
	}
}

static void put_ue(struct bitw *w, uint32_t v)
{
	unsigned int n = 32 - __builtin_clz(v + 1);

	put_bits(w, n - 1, 0);
	put_bits(w, n, v + 1);
}

static void put_se(struct bitw *w, int32_t v)
{
	put_ue(w, v > 0 ? 2 * (uint32_t)v - 1 : -2 * (uint32_t)v);
}

static void align_zero(struct bitw *w)
{
	if (w->bit)
		put_bits(w, 8 - w->bit, 0);
}

/* the RBSP as a NAL unit with start code and emulation prevention */
static void put_nal(struct bytes *out, unsigned int type, struct bitw *w)
{
	uint8_t sc[5] = { 0, 0, 0, 1, 0x60 | type };
	unsigned int zeros = 0;
	size_t i;

	put_bits(w, 1, 1);
	align_zero(w);
	if (w->b.err) {
		out->err = 1;
		return;
	}
	bytes_put(out, sc, sizeof(sc));
	for (i = 0; i < w->b.n; i++) {
		const uint8_t c = w->b.p[i], epb = 3;

		if (zeros >= 2 && c <= 3) {
			bytes_put(out, &epb, 1);
			zeros = 0;
		}
		bytes_put(out, &c, 1);
		zeros = c ? 0 : zeros + 1;
	}
	bytes_free(&w->b);
}

/* Exp-Golomb reader over a NAL payload, skipping emulation prevention */
struct bitr {
	const uint8_t *p, *end;
	unsigned int zeros, cur, left;
	int overrun;
};

static unsigned int get_bit(struct bitr *r)
{
	if (!r->left) {
		if (r->p < r->end && r->zeros >= 2 && *r->p == 3) {
			r->p++;
			r->zeros = 0;
		}
		if (r->p >= r->end) {
			r->overrun = 1;
			return 0;
		}
		r->cur = *r->p++;
		r->zeros = r->cur ? 0 : r->zeros + 1;
		r->left = 8;
	}
	return (r->cur >> --r->left) & 1;
}

static uint32_t get_bits(struct bitr *r, unsigned int n)
{
	uint32_t v = 0;

	while (n--)
		v = v << 1 | get_bit(r);
	return v;
}

static uint32_t get_ue(struct bitr *r)
{
	unsigned int n = 0;

	while (!get_bit(r) && n < 32 && !r->overrun)
		n++;
	return n >= 32 ? 0 : (1u << n) - 1 + get_bits(r, n);
}

/* slice header up to num_ref_idx_active_override_flag (7.3.3) */
int h264_parse_slice(const uint8_t *nal, size_t size, const VAPictureParameterBufferH264 *p,
		     struct h264_slice_header *h)
{
	struct bitr r = { .p = nal + 1, .end = nal + size };
	unsigned int field = 0, type;

	if (size < 2)
		return -1;
	h->nal_type = nal[0] & 0x1f;
	if (h->nal_type != 1 && h->nal_type != 5)
		return -1;
	get_ue(&r);
	h->slice_type = get_ue(&r) % 5;
	h->pps_id = get_ue(&r);
	get_bits(&r, p->seq_fields.bits.log2_max_frame_num_minus4 + 4);
	if (!p->seq_fields.bits.frame_mbs_only_flag) {
		field = get_bit(&r);
		if (field)
			get_bit(&r);
	}
	if (h->nal_type == 5)
		get_ue(&r);
	if (p->seq_fields.bits.pic_order_cnt_type == 0) {
		get_bits(&r, p->seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4 + 4);
		if (p->pic_fields.bits.pic_order_present_flag && !field)
			get_ue(&r);
	} else if (p->seq_fields.bits.pic_order_cnt_type == 1 &&
		   !p->seq_fields.bits.delta_pic_order_always_zero_flag) {
		get_ue(&r);
		if (p->pic_fields.bits.pic_order_present_flag && !field)
			get_ue(&r);
	}
	if (p->pic_fields.bits.redundant_pic_cnt_present_flag)
		get_ue(&r);
	type = h->slice_type;
	if (type == 1)
		get_bit(&r);
	h->override = type == 0 || type == 1 || type == 3 ? get_bit(&r) : 0;
	return r.overrun ? -1 : 0;
}

static const uint8_t zigzag4[16] = { 0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15 };
static const uint8_t zigzag8[64] = {
	0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

static int flat(const uint8_t *l, unsigned int n)
{
	while (n--)
		if (l[n] != 16)
			return 0;
	return 1;
}

static int h264_flat(const VAPictureParameterBufferH264 *p, const VAIQMatrixBufferH264 *iq)
{
	return flat(&iq->ScalingList4x4[0][0], sizeof(iq->ScalingList4x4)) &&
	       (!p->pic_fields.bits.transform_8x8_mode_flag ||
		flat(&iq->ScalingList8x8[0][0], sizeof(iq->ScalingList8x8)));
}

int h264_needs_high(const VAPictureParameterBufferH264 *p, const VAIQMatrixBufferH264 *iq)
{
	return p->pic_fields.bits.transform_8x8_mode_flag || !h264_flat(p, iq) ||
	       p->second_chroma_qp_index_offset != p->chroma_qp_index_offset ||
	       p->seq_fields.bits.chroma_format_idc != 1 || p->bit_depth_luma_minus8 ||
	       p->bit_depth_chroma_minus8;
}

unsigned int h264_dpb_frames(const VAPictureParameterBufferH264 *p)
{
	unsigned int n = p->num_ref_frames;

	return n < 1 ? 1 : n > H264_MAX_DPB ? H264_MAX_DPB : n;
}

/* the lowest level of Table A-1 holding the frame and the DPB */
static unsigned int h264_level(unsigned int mbs, unsigned int dpb, int min31)
{
	static const struct {
		uint32_t max_fs, max_dpb_mbs;
		uint8_t level;
	} t[] = {
		{ 396, 2376, 20 }, { 792, 4752, 21 }, { 1620, 8100, 30 }, { 3600, 18000, 31 },
		{ 5120, 20480, 32 }, { 8192, 32768, 41 }, { 8704, 34816, 42 }, { 22080, 110400, 50 },
		{ 36864, 184320, 51 },
	};
	unsigned int i;

	for (i = 0; i < sizeof(t) / sizeof(t[0]); i++)
		if (mbs <= t[i].max_fs && mbs * dpb <= t[i].max_dpb_mbs && (!min31 || t[i].level >= 31))
			return t[i].level;
	return 51;
}

/*
 * VA-API leaves out the level (the lowest holding frame and DPB), the POC
 * type 1 offsets and the reorder depth (the caller's: the VUI lets the
 * decoder output pictures as early as the stream allows).
 */
void h264_put_sps(struct bytes *out, const VAPictureParameterBufferH264 *p, unsigned int profile_idc,
		  unsigned int reorder)
{
	const unsigned int w = p->picture_width_in_mbs_minus1 + 1, h = p->picture_height_in_mbs_minus1 + 1;
	const unsigned int dpb = h264_dpb_frames(p), frame_mbs_only = p->seq_fields.bits.frame_mbs_only_flag;
	struct bitw b = { 0 };

	put_bits(&b, 8, profile_idc);
	put_bits(&b, 8, profile_idc == 66 ? 0xc0 : 0);	/* Constrained Baseline */
	put_bits(&b, 8, h264_level(w * h, dpb, p->seq_fields.bits.MinLumaBiPredSize8x8));
	put_ue(&b, 0);
	if (profile_idc == 100) {
		put_ue(&b, p->seq_fields.bits.chroma_format_idc);
		put_ue(&b, p->bit_depth_luma_minus8);
		put_ue(&b, p->bit_depth_chroma_minus8);
		put_bits(&b, 1, 0);
		put_bits(&b, 1, 0);		/* the scaling lists in the PPS */
	}
	put_ue(&b, p->seq_fields.bits.log2_max_frame_num_minus4);
	put_ue(&b, p->seq_fields.bits.pic_order_cnt_type);
	if (p->seq_fields.bits.pic_order_cnt_type == 0) {
		put_ue(&b, p->seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4);
	} else if (p->seq_fields.bits.pic_order_cnt_type == 1) {
		put_bits(&b, 1, p->seq_fields.bits.delta_pic_order_always_zero_flag);
		put_se(&b, 0);
		put_se(&b, 0);
		put_ue(&b, 0);
	}
	put_ue(&b, p->num_ref_frames);
	put_bits(&b, 1, p->seq_fields.bits.gaps_in_frame_num_value_allowed_flag);
	put_ue(&b, w - 1);
	/* VA-API gives the frame height, the SPS map units */
	put_ue(&b, (frame_mbs_only ? h : h / 2) - 1);
	put_bits(&b, 1, frame_mbs_only);
	if (!frame_mbs_only)
		put_bits(&b, 1, p->seq_fields.bits.mb_adaptive_frame_field_flag);
	put_bits(&b, 1, p->seq_fields.bits.direct_8x8_inference_flag);
	put_bits(&b, 1, 0);
	/* VUI: only bitstream_restriction, for the output delay */
	put_bits(&b, 1, 1);
	put_bits(&b, 8, 0);
	put_bits(&b, 1, 1);
	put_bits(&b, 1, 1);
	put_ue(&b, 0);
	put_ue(&b, 0);
	put_ue(&b, 16);
	put_ue(&b, 16);
	put_ue(&b, reorder < dpb ? reorder : dpb);
	put_ue(&b, dpb);
	put_nal(out, 7, &b);
}

/* a scaling list given in raster order (VA-API) as coded */
static void put_scaling_list(struct bitw *b, const uint8_t *raster, const uint8_t *scan, unsigned int n)
{
	int last = 8;
	unsigned int i;

	put_bits(b, 1, 1);
	for (i = 0; i < n; i++) {
		int v = raster[scan[i]];

		put_se(b, ((v - last + 128) & 255) - 128);
		last = v;
	}
}

/* the default reference counts: the active counts of slices not overriding them */
void h264_put_pps(struct bytes *out, const VAPictureParameterBufferH264 *p, const VAIQMatrixBufferH264 *iq,
		  unsigned int pps_id, unsigned int l0_default, unsigned int l1_default)
{
	const unsigned int t8 = p->pic_fields.bits.transform_8x8_mode_flag;
	const int lists = !h264_flat(p, iq);
	struct bitw b = { 0 };
	unsigned int i;

	put_ue(&b, pps_id);
	put_ue(&b, 0);
	put_bits(&b, 1, p->pic_fields.bits.entropy_coding_mode_flag);
	put_bits(&b, 1, p->pic_fields.bits.pic_order_present_flag);
	put_ue(&b, 0);			/* FMO is not in the profiles offered */
	put_ue(&b, l0_default);
	put_ue(&b, l1_default);
	put_bits(&b, 1, p->pic_fields.bits.weighted_pred_flag);
	put_bits(&b, 2, p->pic_fields.bits.weighted_bipred_idc);
	put_se(&b, p->pic_init_qp_minus26);
	put_se(&b, p->pic_init_qs_minus26);
	put_se(&b, p->chroma_qp_index_offset);
	put_bits(&b, 1, p->pic_fields.bits.deblocking_filter_control_present_flag);
	put_bits(&b, 1, p->pic_fields.bits.constrained_intra_pred_flag);
	put_bits(&b, 1, p->pic_fields.bits.redundant_pic_cnt_present_flag);
	if (t8 || lists || p->second_chroma_qp_index_offset != p->chroma_qp_index_offset) {
		put_bits(&b, 1, t8);
		/* VA-API passes the resulting matrices: all coded explicitly */
		put_bits(&b, 1, lists);
		for (i = 0; lists && i < 6; i++)
			put_scaling_list(&b, iq->ScalingList4x4[i], zigzag4, 16);
		for (i = 0; lists && t8 && i < 2; i++)
			put_scaling_list(&b, iq->ScalingList8x8[i], zigzag8, 64);
		put_se(&b, p->second_chroma_qp_index_offset);
	}
	put_nal(out, 8, &b);
}

const uint8_t mpeg2_default_intra[64] = {
	8, 16, 16, 19, 16, 19, 22, 22, 22, 22, 22, 22, 26, 24, 26, 27,
	27, 27, 26, 26, 26, 26, 27, 27, 27, 29, 29, 29, 34, 34, 34, 29,
	29, 29, 27, 27, 29, 29, 32, 32, 34, 34, 37, 38, 37, 35, 35, 34,
	35, 38, 38, 40, 40, 40, 48, 48, 46, 46, 56, 56, 58, 69, 69, 83,
};

const uint8_t mpeg2_default_non_intra[64] = {
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
};

static void put_start_code(struct bitw *b, uint8_t code)
{
	align_zero(b);
	put_bits(b, 24, 1);
	put_bits(b, 8, code);
}

static void put_bitw(struct bytes *out, struct bitw *b)
{
	align_zero(b);
	if (b->b.err)
		out->err = 1;
	else
		bytes_put(out, b->b.p, b->b.n);
	bytes_free(&b->b);
}

/* Main profile at the lowest level holding the size; rate and VBV that level's maximum */
void mpeg2_put_sequence(struct bytes *out, unsigned int width, unsigned int height)
{
	const int main_level = width <= 720 && height <= 576, h1440 = width <= 1440 && height <= 1152;
	struct bitw b = { 0 };

	put_start_code(&b, 0xb3);
	put_bits(&b, 12, width & 0xfff);
	put_bits(&b, 12, height & 0xfff);
	put_bits(&b, 4, 1);		/* aspect, frame rate: display only */
	put_bits(&b, 4, 4);
	put_bits(&b, 18, main_level ? 37500 : h1440 ? 150000 : 200000);
	put_bits(&b, 1, 1);
	put_bits(&b, 10, main_level ? 112 : h1440 ? 448 : 597);
	put_bits(&b, 3, 0);		/* matrices: the quant matrix extension */
	put_start_code(&b, 0xb5);
	put_bits(&b, 4, 1);
	put_bits(&b, 8, main_level ? 0x48 : h1440 ? 0x46 : 0x44);
	put_bits(&b, 1, 0);		/* frame and field pictures */
	put_bits(&b, 2, 1);		/* 4:2:0 */
	put_bits(&b, 2, width >> 12);
	put_bits(&b, 2, height >> 12);
	put_bits(&b, 12, 0);
	put_bits(&b, 1, 1);
	put_bits(&b, 8, 0);
	put_bits(&b, 1, 0);
	put_bits(&b, 7, 0);
	put_bitw(out, &b);
}

void mpeg2_put_picture(struct bytes *out, const VAPictureParameterBufferMPEG2 *p,
		       unsigned int temporal_reference)
{
	const unsigned int type = p->picture_coding_type;
	struct bitw b = { 0 };

	put_start_code(&b, 0x00);
	put_bits(&b, 10, temporal_reference & 0x3ff);
	put_bits(&b, 3, type);
	put_bits(&b, 16, 0xffff);
	if (type == 2 || type == 3)
		put_bits(&b, 4, 7);	/* MPEG-2: the f_codes in the extension */
	if (type == 3)
		put_bits(&b, 4, 7);
	put_bits(&b, 1, 0);
	put_start_code(&b, 0xb5);
	put_bits(&b, 4, 8);
	put_bits(&b, 16, p->f_code & 0xffff);
	put_bits(&b, 2, p->picture_coding_extension.bits.intra_dc_precision);
	put_bits(&b, 2, p->picture_coding_extension.bits.picture_structure);
	put_bits(&b, 1, p->picture_coding_extension.bits.top_field_first);
	put_bits(&b, 1, p->picture_coding_extension.bits.frame_pred_frame_dct);
	put_bits(&b, 1, p->picture_coding_extension.bits.concealment_motion_vectors);
	put_bits(&b, 1, p->picture_coding_extension.bits.q_scale_type);
	put_bits(&b, 1, p->picture_coding_extension.bits.intra_vlc_format);
	put_bits(&b, 1, p->picture_coding_extension.bits.alternate_scan);
	put_bits(&b, 1, p->picture_coding_extension.bits.repeat_first_field);
	put_bits(&b, 1, p->picture_coding_extension.bits.progressive_frame);	/* chroma_420_type */
	put_bits(&b, 1, p->picture_coding_extension.bits.progressive_frame);
	put_bits(&b, 1, 0);
	put_bitw(out, &b);
}

void mpeg2_put_quant(struct bytes *out, const uint8_t *intra, const uint8_t *non_intra)
{
	struct bitw b = { 0 };
	unsigned int i;

	put_start_code(&b, 0xb5);
	put_bits(&b, 4, 3);
	put_bits(&b, 1, 1);
	for (i = 0; i < 64; i++)
		put_bits(&b, 8, intra[i]);
	put_bits(&b, 1, 1);
	for (i = 0; i < 64; i++)
		put_bits(&b, 8, non_intra[i]);
	put_bits(&b, 2, 0);
	put_bitw(out, &b);
}

/* encapsulated BDU: stop bit, emulation prevention */
static void put_bdu(struct bytes *out, uint8_t code, struct bitw *w)
{
	static const uint8_t epb = 3;
	const uint8_t sc[4] = { 0, 0, 1, code };
	unsigned int zeros = 0;
	size_t i;

	put_bits(w, 1, 1);
	align_zero(w);
	bytes_put(out, sc, sizeof(sc));
	for (i = 0; !w->b.err && i < w->b.n; i++) {
		if (zeros >= 2 && w->b.p[i] <= 3) {
			bytes_put(out, &epb, 1);
			zeros = 0;
		}
		bytes_put(out, &w->b.p[i], 1);
		zeros = w->b.p[i] ? 0 : zeros + 1;
	}
	if (w->b.err)
		out->err = 1;
	bytes_free(&w->b);
}

/*
 * Advanced Profile sequence and entry point headers. No display extension and
 * no HRD parameters, which VA-API passes neither and the pictures do not need.
 */
void vc1_put_headers(struct bytes *out, const VAPictureParameterBufferVC1 *p, int postprocflag)
{
	const unsigned int w = (p->coded_width + 1) / 2 - 1, h = (p->coded_height + 1) / 2 - 1;
	struct bitw b = { 0 };

	put_bits(&b, 2, 3);		/* Advanced Profile, level 3, 4:2:0 */
	put_bits(&b, 3, 3);
	put_bits(&b, 2, 1);
	put_bits(&b, 3, 7);		/* frame and bit rate for post-processing: informative */
	put_bits(&b, 5, 31);
	put_bits(&b, 1, postprocflag);
	put_bits(&b, 12, w);
	put_bits(&b, 12, h);
	put_bits(&b, 1, p->sequence_fields.bits.pulldown);
	put_bits(&b, 1, p->sequence_fields.bits.interlace);
	put_bits(&b, 1, p->sequence_fields.bits.tfcntrflag);
	put_bits(&b, 1, p->sequence_fields.bits.finterpflag);
	put_bits(&b, 1, 1);		/* reserved */
	put_bits(&b, 1, p->sequence_fields.bits.psf);
	put_bits(&b, 2, 0);		/* display extension, HRD */
	put_bdu(out, 0x0f, &b);

	memset(&b, 0, sizeof(b));
	put_bits(&b, 1, p->entrypoint_fields.bits.broken_link);
	put_bits(&b, 1, p->entrypoint_fields.bits.closed_entry);
	put_bits(&b, 1, p->entrypoint_fields.bits.panscan_flag);
	put_bits(&b, 1, p->reference_fields.bits.reference_distance_flag);
	put_bits(&b, 1, p->entrypoint_fields.bits.loopfilter);
	put_bits(&b, 1, p->fast_uvmc_flag);
	put_bits(&b, 1, p->mv_fields.bits.extended_mv_flag);
	put_bits(&b, 2, p->pic_quantizer_fields.bits.dquant);
	put_bits(&b, 1, p->transform_fields.bits.variable_sized_transform_flag);
	put_bits(&b, 1, p->sequence_fields.bits.overlap);
	put_bits(&b, 2, p->pic_quantizer_fields.bits.quantizer);
	put_bits(&b, 1, 0);		/* the coded size is the sequence's */
	if (p->mv_fields.bits.extended_mv_flag)
		put_bits(&b, 1, p->mv_fields.bits.extended_dmv_flag);
	put_bits(&b, 1, p->range_mapping_fields.bits.luma_flag);
	if (p->range_mapping_fields.bits.luma_flag)
		put_bits(&b, 3, p->range_mapping_fields.bits.luma);
	put_bits(&b, 1, p->range_mapping_fields.bits.chroma_flag);
	if (p->range_mapping_fields.bits.chroma_flag)
		put_bits(&b, 3, p->range_mapping_fields.bits.chroma);
	put_bdu(out, 0x0e, &b);
}
