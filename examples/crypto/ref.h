/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Host reference: plain C, written independently of the SPU kernels, and an
 * AES-NI path for the comparison.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef REF_H
#define REF_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* iv = state words 12..15 as bytes: LE counter, nonce */
void ref_chacha20(const uint8_t key[32], const uint8_t iv[16], uint8_t *p, size_t n);
void ref_aes128_ctr(const uint8_t key[16], const uint8_t iv[16], uint8_t *p, size_t n);
int ref_have_aesni(void);
void ref_aes128_ctr_ni(const uint8_t key[16], const uint8_t iv[16], uint8_t *p, size_t n);

extern const uint32_t ref_sha256_iv[8];
void ref_sha256_blocks(uint32_t h[8], const uint8_t *p, size_t blocks);
void ref_sha256(const uint8_t *p, size_t n, uint8_t out[32]);
/* HMAC states behind the key block, and U1 for block index i */
void ref_hmac_setup(const uint8_t *key, size_t n, uint32_t inner[8], uint32_t outer[8]);
void ref_pbkdf2_u1(const uint32_t inner[8], const uint32_t outer[8], const uint8_t *salt, size_t n,
		   uint32_t i, uint32_t u[8]);
void ref_pbkdf2(const uint8_t *pass, size_t npass, const uint8_t *salt, size_t nsalt,
		uint32_t iterations, uint8_t *out, size_t nout);

#ifdef __cplusplus
}
#endif

#endif
