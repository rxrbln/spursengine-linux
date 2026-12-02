/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPU_CRYPTO_H
#define SPU_CRYPTO_H

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <stdint.h>
#include "../crypto_job.h"

typedef vector unsigned int vu32;
typedef vector unsigned char vu8;

#define CHUNK 512	/* cipher kernels work on multiples of this */

/* xors n bytes (rounded up to CHUNK) with the key stream, advances the counter */
void chacha20_xor(vu8 *p, unsigned int n, const uint32_t key[8], uint32_t iv[4]);
void aes_init(void);
void aes128_expand(const vu8 *key, vu8 rk[11]);
void aes128_ctr_xor(vu8 *p, unsigned int n, const vu8 rk[11], vu32 *ctr);

/* 4 messages side by side: state[i] holds word i of each lane */
void sha256_x4(vu32 state[8], const vu32 *p0, const vu32 *p1, const vu32 *p2, const vu32 *p3,
	       unsigned int blocks);
void sha256_rounds(vu32 state[8], vu32 w[16]);

/* the 4x4 word transpose, also from lanes to rows */
static inline void transpose(vu32 *a, vu32 *b, vu32 *c, vu32 *d)
{
	const vu8 hi = { 0, 1, 2, 3, 16, 17, 18, 19, 4, 5, 6, 7, 20, 21, 22, 23 };
	const vu8 lo = { 8, 9, 10, 11, 24, 25, 26, 27, 12, 13, 14, 15, 28, 29, 30, 31 };
	const vu32 ac = spu_shuffle(*a, *c, hi), ac2 = spu_shuffle(*a, *c, lo);
	const vu32 bd = spu_shuffle(*b, *d, hi), bd2 = spu_shuffle(*b, *d, lo);

	*a = spu_shuffle(ac, bd, hi);
	*b = spu_shuffle(ac, bd, lo);
	*c = spu_shuffle(ac2, bd2, hi);
	*d = spu_shuffle(ac2, bd2, lo);
}

void dma_wait(unsigned int mask);
void sha256_job(uint64_t ea, uint32_t count);
void pbkdf2_job(uint64_t ea, uint32_t count, uint32_t iterations);

#endif
