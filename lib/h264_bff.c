// SPDX-License-Identifier: GPL-2.0
/*
 * H.264 field pairs coded top field first, displayed bottom field first.
 *
 * Without B pictures the encoder firmware predicts wrongly when it codes the
 * bottom field first. It codes the top field first instead, with picture
 * order counts 2n and 2n + 1; here the bottom field's becomes 2n - 1 (-1
 * after an IDR picture). The stream must come without HRD parameters, whose
 * output delays would contradict that.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "h264_bff.h"

enum { NAL_SLICE = 1, NAL_IDR = 5, NAL_SPS = 7 };

struct rbsp {
	uint8_t *d;
	size_t bits, pos;
};

/* zeros behind the end */
static uint32_t get(struct rbsp *r, unsigned int n)
{
	uint32_t v = 0;

	for (; n--; r->pos++)
		v = v << 1 | (r->pos < r->bits ? r->d[r->pos / 8] >> (7 - r->pos % 8) & 1 : 0);
	return v;
}

static uint32_t ue(struct rbsp *r)
{
	unsigned int z = 0;

	while (z < 31 && r->pos < r->bits && !get(r, 1))
		z++;
	return (1u << z) - 1 + get(r, z);
}

static void set(struct rbsp *r, size_t pos, unsigned int n, uint32_t v)
{
	for (; n--; pos++) {
		uint8_t m = 0x80 >> pos % 8;

		r->d[pos / 8] = (r->d[pos / 8] & ~m) | (v >> n & 1 ? m : 0);
	}
}

static int parse_sps(struct h264_bff *h, struct rbsp *r)
{
	unsigned int profile;

	memset(h, 0, sizeof(*h));
	r->pos = 8;
	profile = get(r, 8);
	get(r, 16);
	ue(r);
	if (profile == 100) {
		/* 4:2:0, 8 bit, no scaling lists: what the encoder is set to */
		if (ue(r) != 1 || ue(r) || ue(r) || get(r, 2))
			return -EPROTO;
	} else if (profile != 77) {
		return -EPROTO;
	}
	h->frame_num_bits = ue(r) + 4;
	if (ue(r))			/* pic_order_cnt_type */
		return -EPROTO;
	h->poc_bits = ue(r) + 4;
	ue(r);
	get(r, 1);
	ue(r);
	ue(r);
	if (get(r, 1))			/* frame_mbs_only_flag */
		return -EPROTO;
	if (r->pos >= r->bits || h->frame_num_bits > 16 || h->poc_bits > 16)
		return -EPROTO;
	h->valid = 1;
	return 0;
}

static int edit_slice(const struct h264_bff *h, struct rbsp *r, int bottom)
{
	const int idr = (r->d[0] & 31) == NAL_IDR;
	size_t at;

	r->pos = 8;
	ue(r);
	ue(r);
	ue(r);
	get(r, h->frame_num_bits);
	if (!get(r, 1) || (int)get(r, 1) != bottom)
		return -EPROTO;
	if (idr)
		ue(r);
	at = r->pos;
	if (at + h->poc_bits > r->bits)
		return -EPROTO;
	if (bottom)
		set(r, at, h->poc_bits, get(r, h->poc_bits) - 2);
	return 0;
}

/* one NAL unit without its emulation prevention bytes */
static int edit(struct h264_bff *h, struct rbsp *r, int bottom)
{
	const unsigned int type = r->d[0] & 31;

	if (type == NAL_SPS)
		return parse_sps(h, r);
	if (type != NAL_SLICE && type != NAL_IDR)
		return 0;
	return h->valid ? edit_slice(h, r, bottom) : -EPROTO;
}

static size_t start_code(const uint8_t *d, size_t i, size_t n)
{
	for (; i + 3 <= n; i++)
		if (!d[i] && !d[i + 1] && d[i + 2] == 1)
			return i;
	return n;
}

/* the NAL units of one field */
static int field(struct h264_bff *h, const uint8_t *d, size_t n, int bottom, uint8_t *tmp, uint8_t *out, size_t *len)
{
	size_t i = start_code(d, 0, n), o = *len;

	memcpy(out + o, d, i);
	o += i;
	while (i < n) {
		size_t next = start_code(d, i + 3, n), end = next, k;
		struct rbsp r = { tmp, 0, 0 };
		unsigned int zeros = 0;
		size_t m = 0;
		int ret;

		while (end > i + 3 && !d[end - 1])
			end--;
		for (k = i + 3; k < end; k++) {
			if (zeros >= 2 && d[k] == 3) {
				zeros = 0;
				continue;
			}
			zeros = d[k] ? 0 : zeros + 1;
			tmp[m++] = d[k];
		}
		if (!m)
			return -EPROTO;
		r.bits = 8 * m;
		ret = edit(h, &r, bottom);
		if (ret)
			return ret;
		memcpy(out + o, d + i, 3);
		o += 3;
		for (k = zeros = 0; k < m; k++) {
			if (zeros >= 2 && tmp[k] <= 3) {
				out[o++] = 3;
				zeros = 0;
			}
			zeros = tmp[k] ? 0 : zeros + 1;
			out[o++] = tmp[k];
		}
		/* after cabac_zero_words */
		if (!tmp[m - 1])
			out[o++] = 3;
		memcpy(out + o, d + end, next - end);
		o += next - end;
		i = next;
	}
	*len = o;
	return 0;
}

int h264_bff_rewrite(struct h264_bff *h, uint8_t **data, size_t *size, size_t *field_size)
{
	size_t len = 0, first;
	uint8_t *out, *tmp;
	int ret;

	if (!*field_size || *field_size >= *size)
		return -EPROTO;
	/* at most one prevention byte per two bytes */
	out = malloc(*size + *size / 2 + 16);
	tmp = malloc(*size);
	ret = out && tmp ? 0 : -ENOMEM;
	if (!ret)
		ret = field(h, *data, *field_size, 0, tmp, out, &len);
	first = len;
	if (!ret)
		ret = field(h, *data + *field_size, *size - *field_size, 1, tmp, out, &len);
	free(tmp);
	if (ret) {
		free(out);
		return ret;
	}
	free(*data);
	*data = out;
	*size = len;
	*field_size = first;
	return 0;
}
