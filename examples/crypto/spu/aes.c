/* SPDX-License-Identifier: GPL-2.0 */
/*
 * AES-128-CTR (FIPS 197, SP 800-38A). SubBytes is 8 shuffles over the whole
 * S-box and selects by the top 3 bits: no load address depends on data.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_crypto.h"

#define LANES 8

static vu8 sbox[16];

/* S-box from the generator 3 and its inverse */
void aes_init(void)
{
	uint8_t *const s = (uint8_t *)sbox;
	uint8_t p = 1, q = 1;

	do {
		uint8_t x;

		p ^= (p << 1) ^ (p & 0x80 ? 0x1b : 0);
		q ^= q << 1;
		q ^= q << 2;
		q ^= q << 4;
		if (q & 0x80)
			q ^= 9;
		x = q ^ (q << 1 | q >> 7) ^ (q << 2 | q >> 6) ^ (q << 3 | q >> 5) ^ (q << 4 | q >> 4);
		s[p] = x ^ 0x63;
	} while (p != 1);
	s[0] = 0x63;
}

static inline vu8 sub_bytes(vu8 x, const vu8 s[16])
{
	const vu8 i = spu_and(x, 0x1f);
	const vu8 b7 = (vu8)spu_cmpgt(x, 127);
	const vu8 b6 = (vu8)spu_cmpgt(spu_slqw(x, 1), 127);
	const vu8 b5 = (vu8)spu_cmpgt(spu_slqw(x, 2), 127);
	const vu8 t0 = spu_sel(spu_shuffle(s[0], s[1], i), spu_shuffle(s[2], s[3], i), b5);
	const vu8 t1 = spu_sel(spu_shuffle(s[4], s[5], i), spu_shuffle(s[6], s[7], i), b5);
	const vu8 t2 = spu_sel(spu_shuffle(s[8], s[9], i), spu_shuffle(s[10], s[11], i), b5);
	const vu8 t3 = spu_sel(spu_shuffle(s[12], s[13], i), spu_shuffle(s[14], s[15], i), b5);

	return spu_sel(spu_sel(t0, t1, b6), spu_sel(t2, t3, b6), b7);
}

void aes128_expand(const vu8 *key, vu8 rk[11])
{
	const vu8 rotword = { 13, 14, 15, 12, 13, 14, 15, 12, 13, 14, 15, 12, 13, 14, 15, 12 };
	uint32_t rcon = 1;
	vu8 k = *key;

	rk[0] = k;
	for (unsigned int r = 1; r <= 10; r++) {
		const vu8 t = sub_bytes(spu_shuffle(k, k, rotword), sbox);

		k = spu_xor(k, spu_rlmaskqwbyte(k, -4));
		k = spu_xor(k, spu_rlmaskqwbyte(k, -8));
		k = spu_xor(spu_xor(k, t), (vu8)spu_splats(rcon << 24));
		rk[r] = k;
		rcon = (rcon << 1) ^ (rcon & 0x80 ? 0x11b : 0);
	}
}

/* 128 bit big-endian add of a small number */
static inline vu32 ctr_add(vu32 c, unsigned int n)
{
	const vu32 a = spu_insert(n, spu_splats(0u), 3);
	const vu32 k0 = spu_slqwbyte(spu_genc(c, a), 4);
	const vu32 k1 = spu_slqwbyte(spu_gencx(c, a, k0), 4);
	const vu32 k2 = spu_slqwbyte(spu_gencx(c, a, k1), 4);

	return spu_addx(c, a, k2);
}

void aes128_ctr_xor(vu8 *p, unsigned int n, const vu8 rk[11], vu32 *ctr)
{
	const vu8 shiftrows = { 0, 5, 10, 15, 4, 9, 14, 3, 8, 13, 2, 7, 12, 1, 6, 11 };
	const vu8 rot1 = { 1, 2, 3, 0, 5, 6, 7, 4, 9, 10, 11, 8, 13, 14, 15, 12 };
	const vu8 rot2 = { 2, 3, 0, 1, 6, 7, 4, 5, 10, 11, 8, 9, 14, 15, 12, 13 };
	vu32 c = *ctr;
	vu8 s[16];
	unsigned int i;

#pragma GCC unroll 16
	for (i = 0; i < 16; i++)
		s[i] = sbox[i];
	for (n = (n + CHUNK - 1) / CHUNK * (CHUNK / (16 * LANES)); n; n--, p += LANES) {
		vu8 b[LANES];

		/* the carry out of the low word is rare and public */
		if (__builtin_expect(spu_extract(c, 3) > 0xffffffffu - LANES, 0)) {
			for (i = 0; i < LANES; i++)
				b[i] = spu_xor((vu8)ctr_add(c, i), rk[0]);
		} else {
#pragma GCC unroll 8
			for (i = 0; i < LANES; i++)
				b[i] = spu_xor((vu8)spu_add(c, ((vu32){ 0, 0, 0, i })), rk[0]);
		}
		c = ctr_add(c, LANES);
#pragma GCC unroll 9
		for (unsigned int r = 1; r < 10; r++)
#pragma GCC unroll 8
			for (i = 0; i < LANES; i++) {
				const vu8 a = sub_bytes(spu_shuffle(b[i], b[i], shiftrows), s);
				const vu8 a1 = spu_shuffle(a, a, rot1);
				const vu8 t = spu_xor(a, a1);
				const vu8 x2 = spu_xor(spu_and(spu_slqw(t, 1), 0xfe),
						       spu_and((vu8)spu_cmpgt(t, 127), 0x1b));

				b[i] = spu_xor(spu_xor(spu_xor(x2, a1), spu_shuffle(t, t, rot2)), rk[r]);
			}
#pragma GCC unroll 8
		for (i = 0; i < LANES; i++)
			p[i] = spu_xor(p[i], spu_xor(sub_bytes(spu_shuffle(b[i], b[i], shiftrows), s), rk[10]));
	}
	*ctr = c;
}
