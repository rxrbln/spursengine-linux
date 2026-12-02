/* SPDX-License-Identifier: GPL-2.0 */
/*
 * A superblock row's reconstruction commands (dav1d's src/spe/ir_spe.h) as
 * one upload: commands, chunk bounds, coefficients, transform types and
 * palettes, byte swapped, their addresses the card's.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef AV1PACK_HPP
#define AV1PACK_HPP

#include <algorithm>
#include "mirror.hpp"
extern "C" {
#include "config.h"
#include "src/tables.h"
#include "src/wedge.h"
#include "src/spe/ir_spe.h"
}

struct Pack {
	std::vector<uint8_t> d;
	std::vector<std::pair<uint8_t *, size_t>> clear;	/* coefficients the SPEs consume */
	bool cf_pack = false;					/* for SPU programs with SPE_CF_PACK */

	/* n bytes of el byte elements, padded for the SPEs' whole quadword reads */
	uint32_t add(const void *p, size_t n, unsigned int el, size_t align = 16)
	{
		const size_t off = (d.size() + align - 1) & ~(align - 1);

		d.resize((off + n + 15) & ~(size_t)15);
		swap_copy(&d[off], (const uint8_t *)p, n, el);
		return off;
	}
	/* 1024 coefficients each: a bitmap of the nonzero quadwords, then those (dav1d's cf_stream.h) */
	uint32_t add_coefs(const void *p, uint32_t &n)
	{
		const uint8_t *s = (const uint8_t *)p;
		const size_t off = (d.size() + 15) & ~(size_t)15;

		d.resize(off);
		for (size_t g = 0; g < n; g += 2048) {
			const size_t h = d.size(), len = std::min<size_t>(2048, n - g);
			uint8_t map[16] = {};

			d.resize(h + 16 + len);
			size_t at = h + 16;

			for (size_t q = 0; q * 16 < len; q++) {
				uint64_t v[2];

				memcpy(v, s + g + 16 * q, 16);
				if (!(v[0] | v[1]))
					continue;
				map[q / 8] |= 0x80 >> (q % 8);
				swap_copy(&d[at], s + g + 16 * q, 16, 2);
				at += 16;
			}
			memcpy(&d[h], map, 16);
			d.resize(at);
		}
		n = d.size() - off;
		return off;
	}
	/* upper bound of add_coefs() */
	static size_t coefs_bound(size_t n) { return n + 16 * (n / 2048 + 2); }
};

/* host addresses into dav1d_masks as offsets from the card's copy */
static inline void mask_ea(uint64_t &p, uint32_t masks)
{
	if (p)
		p = masks + (p - (uintptr_t)&dav1d_masks);
	sw(p);
}

static inline void sw_block(Av1Block &b, bool inter)
{
	if (!inter)
		return;
	for (int i = 0; i < 2; i++)
		sw(b.mv[i].y), sw(b.mv[i].x);
	sw(b.tx_split1);
}

static inline void sw_warp(Dav1dWarpedMotionParams &w)
{
	sw(w.type), swa(w.matrix), swa(w.u.abcd);
}

static inline void sw_nb(struct ir_nb &n)
{
	sw(n.mv.y), sw(n.mv.x);
}

template <class T> static void pack_coefs(Pack &p, T &c, bool consumed)
{
	const uint32_t n = consumed ? c.cf_len : 0, m = consumed ? c.cbi_len : 0;

	if (n)
		p.clear.emplace_back((uint8_t *)(uintptr_t)c.cf, n);
	if (n && p.cf_pack) {
		uint32_t len = n;

		c.cf = p.add_coefs((void *)(uintptr_t)c.cf, len);
		c.cf_len = len;
	} else {
		c.cf = n ? p.add((void *)(uintptr_t)c.cf, n, 2) : 0;
	}
	c.cbi = m ? p.add((void *)(uintptr_t)c.cbi, m, 2) : 0;
}

/* the commands' offset in the pack; the pack will be at card address ea */
static uint32_t pack_ir(Pack &p, const struct ir_cmd *cmds, int n, uint32_t ea, uint32_t masks)
{
	std::vector<struct ir_cmd> v(cmds, cmds + n);

	for (auto &c : v) {
		pack_coefs(p, c, !c.b.skip && !(c.flags & IR_PRED_ONLY));
		c.cf += ea, c.cbi += ea;
		sw(c.cf), sw(c.cbi), sw(c.cf_len), sw(c.cbi_len);
		mask_ea(c.wedge[0], masks), mask_ea(c.wedge[1], masks);
		sw(c.bx), sw(c.by);
		sw_block(c.b, true);
		sw_warp(c.warp);
		for (auto &k : c.s8)
			sw_nb(k);
		for (auto &k : c.obmc)
			sw_nb(k);
	}
	return p.add(v.data(), n * sizeof(v[0]), 1, 128);
}

static uint32_t pack_ip(Pack &p, const struct ip_cmd *cmds, int n, uint32_t ea, uint32_t masks)
{
	std::vector<struct ip_cmd> v(cmds, cmds + n);

	for (auto &c : v) {
		const uint8_t *const dim = dav1d_block_dimensions[c.bs];

		pack_coefs(p, c, !c.b.skip);
		c.cf += ea, c.cbi += ea;
		if (c.pal) {
			const size_t y = c.b.pal_sz[0] ? dim[0] * dim[1] * 8 : 0;
			const size_t uv = c.b.pal_sz[1] ? ((dim[0] + 1) >> 1) * ((dim[1] + 1) >> 1) * 8 : 0;

			c.pal = ea + p.add((void *)(uintptr_t)c.pal, 24, 1);
			c.pal_idx = ea + p.add((void *)(uintptr_t)c.pal_idx, y + uv, 1);
		}
		sw(c.cf), sw(c.cbi), sw(c.cf_len), sw(c.cbi_len), sw(c.pal), sw(c.pal_idx);
		mask_ea(c.ii_mask[0], masks), mask_ea(c.ii_mask[1], masks);
		sw(c.bx), sw(c.by), sw(c.col_start), sw(c.col_end), sw(c.row_start), sw(c.row_end);
		sw(c.edge_flags), sw(c.sm), sw(c.sm_uv);
		sw_block(c.b, c.ii);
	}
	return p.add(v.data(), n * sizeof(v[0]), 1, 128);
}

static inline void sw_frame(struct ir_frame &f)
{
	swa(f.cur), swa(f.stride);
	sw(f.w), sw(f.h), sw(f.bw), sw(f.bh);
	for (auto &r : f.ref)
		swa(r.data), swa(r.stride), sw(r.w), sw(r.h), sw(r.done);
	for (auto &g : f.gmv)
		sw_warp(g);
}

#endif
