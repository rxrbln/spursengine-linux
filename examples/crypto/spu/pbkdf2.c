/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The iterations of PBKDF2-HMAC-SHA256 (RFC 8018): U(i) = HMAC(P, U(i-1)),
 * T ^= U(i), 4 blocks T side by side. The host did the HMAC key setup and U1.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_crypto.h"

#define TAG 0

static struct kdf_lane kl[4] __attribute__((aligned(128)));

/* one compression of a 32 byte value behind a 64 byte HMAC key block */
static inline void hmac_half(const vu32 key[8], const vu32 v[8], vu32 out[8])
{
	vu32 w[16];
	unsigned int i;

	for (i = 0; i < 8; i++) {
		w[i] = v[i];
		w[8 + i] = spu_splats(0u);
		out[i] = key[i];
	}
	w[8] = spu_splats(0x80000000u);
	w[15] = spu_splats((64u + 32) * 8);
	sha256_rounds(out, w);
}

/* 8 words of each lane, word i of all lanes in v[i] */
static void words_x4(vu32 v[8], unsigned int field)
{
	for (unsigned int h = 0; h < 2; h++) {
		for (unsigned int l = 0; l < 4; l++)
			v[4 * h + l] = ((const vu32 *)&kl[l])[2 * field + h];
		transpose(&v[4 * h], &v[4 * h + 1], &v[4 * h + 2], &v[4 * h + 3]);
	}
}

void pbkdf2_job(uint64_t ea, uint32_t count, uint32_t iterations)
{
	while (count) {
		const unsigned int n = count < 4 ? count : 4;
		vu32 inner[8], outer[8], u[8], t[8], x[8];
		unsigned int i, l;

		mfc_get(kl, ea, n * sizeof(*kl), TAG, 0, 0);
		dma_wait(1 << TAG);
		words_x4(inner, 0);
		words_x4(outer, 1);
		words_x4(u, 2);
		words_x4(t, 3);
		for (uint32_t k = 1; k < iterations; k++) {
			hmac_half(inner, u, x);
			hmac_half(outer, x, u);
			for (i = 0; i < 8; i++)
				t[i] = spu_xor(t[i], u[i]);
		}
		for (unsigned int h = 0; h < 2; h++) {
			transpose(&t[4 * h], &t[4 * h + 1], &t[4 * h + 2], &t[4 * h + 3]);
			for (l = 0; l < 4; l++)
				((vu32 *)kl[l].t)[h] = t[4 * h + l];
		}
		mfc_put(kl, ea, n * sizeof(*kl), TAG, 0, 0);
		dma_wait(1 << TAG);
		ea += n * sizeof(*kl);
		count -= n;
	}
}
