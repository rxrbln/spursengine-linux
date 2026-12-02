/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ChaCha20 (RFC 8439), 8 blocks at once: two sets of 4 lanes keep the even
 * pipe busy, the rotations by 16 and 8 are byte shuffles on the odd pipe.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_crypto.h"

#define QR(x, a, b, c, d)						\
	x[a] = spu_add(x[a], x[b]);					\
	x[d] = spu_xor(x[d], x[a]);					\
	x[d] = spu_shuffle(x[d], x[d], rot16);				\
	x[c] = spu_add(x[c], x[d]);					\
	x[b] = spu_rl(spu_xor(x[b], x[c]), 12);				\
	x[a] = spu_add(x[a], x[b]);					\
	x[d] = spu_xor(x[d], x[a]);					\
	x[d] = spu_shuffle(x[d], x[d], rot8);				\
	x[c] = spu_add(x[c], x[d]);					\
	x[b] = spu_rl(spu_xor(x[b], x[c]), 7)

#define DOUBLE_ROUND(x)							\
	QR(x, 0, 4, 8, 12); QR(x, 1, 5, 9, 13);				\
	QR(x, 2, 6, 10, 14); QR(x, 3, 7, 11, 15);			\
	QR(x, 0, 5, 10, 15); QR(x, 1, 6, 11, 12);			\
	QR(x, 2, 7, 8, 13); QR(x, 3, 4, 9, 14)

static inline uint32_t swap32(uint32_t v)
{
	return v >> 24 | (v >> 8 & 0xff00) | (v << 8 & 0xff0000) | v << 24;
}

void chacha20_xor(vu8 *p, unsigned int n, const uint32_t key[8], uint32_t iv[4])
{
	const vu8 rot16 = { 2, 3, 0, 1, 6, 7, 4, 5, 10, 11, 8, 9, 14, 15, 12, 13 };
	const vu8 rot8 = { 1, 2, 3, 0, 5, 6, 7, 4, 9, 10, 11, 8, 13, 14, 15, 12 };
	const vu8 le = { 3, 2, 1, 0, 7, 6, 5, 4, 11, 10, 9, 8, 15, 14, 13, 12 };
	vu32 s[16];
	unsigned int i;

	s[0] = spu_splats(0x61707865u);
	s[1] = spu_splats(0x3320646eu);
	s[2] = spu_splats(0x79622d32u);
	s[3] = spu_splats(0x6b206574u);
	for (i = 0; i < 8; i++)
		s[4 + i] = spu_splats(swap32(key[i]));
	for (i = 1; i < 4; i++)
		s[12 + i] = spu_splats(swap32(iv[i]));
	s[12] = spu_add(spu_splats(swap32(iv[0])), ((vu32){ 0, 1, 2, 3 }));

	const unsigned int chunks = (n + CHUNK - 1) / CHUNK;

	for (n = chunks; n; n--, p += CHUNK / 16) {
		const vu32 c1 = spu_add(s[12], 4);
		vu32 x[16], y[16];

#pragma GCC unroll 16
		for (i = 0; i < 16; i++)
			x[i] = y[i] = s[i];
		y[12] = c1;
		for (int r = 0; r < 10; r++) {
			DOUBLE_ROUND(x);
			DOUBLE_ROUND(y);
		}
#pragma GCC unroll 16
		for (i = 0; i < 16; i++) {
			x[i] = spu_add(x[i], s[i]);
			y[i] = spu_add(y[i], i == 12 ? c1 : s[i]);
		}
#pragma GCC unroll 4
		for (i = 0; i < 4; i++) {
			transpose(&x[4 * i], &x[4 * i + 1], &x[4 * i + 2], &x[4 * i + 3]);
			transpose(&y[4 * i], &y[4 * i + 1], &y[4 * i + 2], &y[4 * i + 3]);
		}
#pragma GCC unroll 4
		for (i = 0; i < 4; i++)
#pragma GCC unroll 4
			for (unsigned int b = 0; b < 4; b++) {
				const vu32 kx = x[4 * i + b], ky = y[4 * i + b];

				p[4 * b + i] = spu_xor(p[4 * b + i], (vu8)spu_shuffle(kx, kx, le));
				p[16 + 4 * b + i] = spu_xor(p[16 + 4 * b + i], (vu8)spu_shuffle(ky, ky, le));
			}
		s[12] = spu_add(s[12], 8);
	}
	iv[0] = swap32(swap32(iv[0]) + 8 * chunks);
}
