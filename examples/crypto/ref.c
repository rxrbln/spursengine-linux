// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <stdlib.h>
#include <string.h>
#include <wmmintrin.h>
#include "ref.h"

static uint32_t rol(uint32_t x, int n) { return x << n | x >> (32 - n); }
static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static void put_be32(uint8_t *p, uint32_t v) { v = __builtin_bswap32(v); memcpy(p, &v, 4); }

/* RFC 8439 */

#define QR(a, b, c, d)						\
	a += b; d = rol(d ^ a, 16); c += d; b = rol(b ^ c, 12);	\
	a += b; d = rol(d ^ a, 8); c += d; b = rol(b ^ c, 7)

void ref_chacha20(const uint8_t key[32], const uint8_t iv[16], uint8_t *p, size_t n)
{
	uint32_t s[16] = { 0x61707865, 0x3320646e, 0x79622d32, 0x6b206574 };

	for (int i = 0; i < 8; i++)
		s[4 + i] = le32(key + 4 * i);
	for (int i = 0; i < 4; i++)
		s[12 + i] = le32(iv + 4 * i);
	for (; n; s[12]++) {
		uint32_t x[16];
		const size_t m = n < 64 ? n : 64;

		memcpy(x, s, 64);
		for (int r = 0; r < 10; r++) {
			QR(x[0], x[4], x[8], x[12]); QR(x[1], x[5], x[9], x[13]);
			QR(x[2], x[6], x[10], x[14]); QR(x[3], x[7], x[11], x[15]);
			QR(x[0], x[5], x[10], x[15]); QR(x[1], x[6], x[11], x[12]);
			QR(x[2], x[7], x[8], x[13]); QR(x[3], x[4], x[9], x[14]);
		}
		for (int i = 0; i < 16; i++)
			x[i] += s[i];
		for (size_t i = 0; i < m; i++)
			p[i] ^= ((uint8_t *)x)[i];
		p += m;
		n -= m;
	}
}

/* FIPS 197 with T-tables (big-endian columns), S-box from log tables */

static uint8_t sb[256];
static uint32_t T[4][256];

static __attribute__((constructor)) void aes_tables(void)
{
	uint8_t lg[256], alog[256], x = 1;

	for (int i = 0; i < 255; i++) {
		alog[i] = x;
		lg[x] = i;
		x ^= (x << 1) ^ (x & 0x80 ? 0x1b : 0);
	}
	for (int i = 0; i < 256; i++) {
		const uint8_t v = i ? alog[(255 - lg[i]) % 255] : 0;
		uint8_t s = 0x63;

		for (int b = 0; b < 5; b++)
			s ^= v << b | v >> (8 - b);
		sb[i] = s;
		const uint8_t s2 = s << 1 ^ (s & 0x80 ? 0x1b : 0);

		T[0][i] = (uint32_t)s2 << 24 | s << 16 | s << 8 | (uint8_t)(s2 ^ s);
		for (int t = 1; t < 4; t++)
			T[t][i] = rol(T[t - 1][i], 24);
	}
}

static void aes_expand(const uint8_t key[16], uint32_t k[44])
{
	uint8_t rc = 1;

	for (int i = 0; i < 4; i++)
		k[i] = be32(key + 4 * i);
	for (int i = 4; i < 44; i++) {
		uint32_t t = k[i - 1];

		if (!(i & 3)) {
			t = rol(t, 8);
			t = (uint32_t)sb[t >> 24] << 24 | sb[t >> 16 & 255] << 16 | sb[t >> 8 & 255] << 8 | sb[t & 255];
			t ^= (uint32_t)rc << 24;
			rc = rc << 1 ^ (rc & 0x80 ? 0x1b : 0);
		}
		k[i] = k[i - 4] ^ t;
	}
}

static void ctr_inc(uint8_t c[16])
{
	for (int i = 15; i >= 0 && !++c[i]; i--)
		;
}

void ref_aes128_ctr(const uint8_t key[16], const uint8_t iv[16], uint8_t *p, size_t n)
{
	uint32_t k[44];
	uint8_t c[16];

	aes_expand(key, k);
	memcpy(c, iv, 16);
	for (; n; ctr_inc(c)) {
		const size_t m = n < 16 ? n : 16;
		uint32_t s[4], t[4];
		uint8_t o[16];

		for (int i = 0; i < 4; i++)
			s[i] = be32(c + 4 * i) ^ k[i];
		for (int r = 1; r < 10; r++) {
			for (int i = 0; i < 4; i++)
				t[i] = T[0][s[i] >> 24] ^ T[1][s[(i + 1) & 3] >> 16 & 255] ^
				       T[2][s[(i + 2) & 3] >> 8 & 255] ^ T[3][s[(i + 3) & 3] & 255] ^ k[4 * r + i];
			memcpy(s, t, 16);
		}
		for (int i = 0; i < 4; i++)
			put_be32(o + 4 * i, ((uint32_t)sb[s[i] >> 24] << 24 | sb[s[(i + 1) & 3] >> 16 & 255] << 16 |
					     sb[s[(i + 2) & 3] >> 8 & 255] << 8 | sb[s[(i + 3) & 3] & 255]) ^ k[40 + i]);
		for (size_t i = 0; i < m; i++)
			p[i] ^= o[i];
		p += m;
		n -= m;
	}
}

int ref_have_aesni(void)
{
	return __builtin_cpu_supports("aes");
}

__attribute__((target("aes,sse4.1")))
void ref_aes128_ctr_ni(const uint8_t key[16], const uint8_t iv[16], uint8_t *p, size_t n)
{
	uint32_t k[44];
	uint8_t c[16];
	__m128i rk[11], b[8];

	aes_expand(key, k);
	for (int i = 0; i < 44; i++)
		put_be32((uint8_t *)rk + 4 * i, k[i]);
	memcpy(c, iv, 16);
	for (; n >= 128; n -= 128, p += 128) {
		for (int i = 0; i < 8; i++) {
			b[i] = _mm_xor_si128(_mm_loadu_si128((__m128i *)c), rk[0]);
			ctr_inc(c);
		}
		for (int r = 1; r < 10; r++)
			for (int i = 0; i < 8; i++)
				b[i] = _mm_aesenc_si128(b[i], rk[r]);
		for (int i = 0; i < 8; i++) {
			__m128i *const d = (__m128i *)p + i;

			_mm_storeu_si128(d, _mm_xor_si128(_mm_loadu_si128(d), _mm_aesenclast_si128(b[i], rk[10])));
		}
	}
	if (n)
		ref_aes128_ctr(key, c, p, n);
}

/* FIPS 180-4 */

const uint32_t ref_sha256_iv[8] = {
	0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
};

/* round constants: the cube roots of the first 64 primes, from integer arithmetic */
static uint32_t K[64];

static __attribute__((constructor)) void sha_constants(void)
{
	int n = 0;

	for (unsigned int p = 2; n < 64; p++) {
		unsigned int d = 2;

		while (d * d <= p && p % d)
			d++;
		if (d * d <= p)
			continue;
		/* largest r with r^3 <= p * 2^96 */
		unsigned __int128 r = 0;

		for (int bit = 34; bit >= 0; bit--) {
			const unsigned __int128 t = r | (unsigned __int128)1 << bit;

			if (t * t * t <= (unsigned __int128)p << 96)
				r = t;
		}
		K[n++] = (uint32_t)r;
	}
}

static uint32_t ror(uint32_t x, int n) { return x >> n | x << (32 - n); }

void ref_sha256_blocks(uint32_t h[8], const uint8_t *p, size_t blocks)
{
	for (; blocks; blocks--, p += 64) {
		uint32_t w[64], s[8];

		for (int i = 0; i < 16; i++)
			w[i] = be32(p + 4 * i);
		for (int i = 16; i < 64; i++)
			w[i] = w[i - 16] + w[i - 7] +
			       (ror(w[i - 15], 7) ^ ror(w[i - 15], 18) ^ w[i - 15] >> 3) +
			       (ror(w[i - 2], 17) ^ ror(w[i - 2], 19) ^ w[i - 2] >> 10);
		memcpy(s, h, 32);
		for (int i = 0; i < 64; i++) {
			const uint32_t t = s[7] + (ror(s[4], 6) ^ ror(s[4], 11) ^ ror(s[4], 25)) +
					   ((s[4] & s[5]) ^ (~s[4] & s[6])) + K[i] + w[i];
			const uint32_t u = (ror(s[0], 2) ^ ror(s[0], 13) ^ ror(s[0], 22)) +
					   ((s[0] & s[1]) | (s[2] & (s[0] | s[1])));

			s[7] = s[6], s[6] = s[5], s[5] = s[4], s[4] = s[3] + t;
			s[3] = s[2], s[2] = s[1], s[1] = s[0], s[0] = t + u;
		}
		for (int i = 0; i < 8; i++)
			h[i] += s[i];
	}
}

/* the end of a message of total bytes whose last n bytes are p */
static void sha_finish(uint32_t h[8], const uint8_t *p, size_t n, uint64_t total, uint8_t out[32])
{
	uint8_t b[128] = { 0 };
	const size_t r = n & 63, blocks = r < 56 ? 1 : 2;

	ref_sha256_blocks(h, p, n / 64);
	if (r)
		memcpy(b, p + n - r, r);
	b[r] = 0x80;
	put_be32(b + 64 * blocks - 8, total >> 29);
	put_be32(b + 64 * blocks - 4, total << 3);
	ref_sha256_blocks(h, b, blocks);
	for (int i = 0; i < 8; i++)
		put_be32(out + 4 * i, h[i]);
}

void ref_sha256(const uint8_t *p, size_t n, uint8_t out[32])
{
	uint32_t h[8];

	memcpy(h, ref_sha256_iv, 32);
	sha_finish(h, p, n, n, out);
}

void ref_hmac_setup(const uint8_t *key, size_t n, uint32_t inner[8], uint32_t outer[8])
{
	uint8_t k[64] = { 0 }, b[64];

	if (n > 64)
		ref_sha256(key, n, k);
	else if (n)
		memcpy(k, key, n);
	for (int i = 0; i < 64; i++)
		b[i] = k[i] ^ 0x36;
	memcpy(inner, ref_sha256_iv, 32);
	ref_sha256_blocks(inner, b, 1);
	for (int i = 0; i < 64; i++)
		b[i] = k[i] ^ 0x5c;
	memcpy(outer, ref_sha256_iv, 32);
	ref_sha256_blocks(outer, b, 1);
}

static void hmac(const uint32_t inner[8], const uint32_t outer[8], const uint8_t *p, size_t n, uint8_t out[32])
{
	uint32_t h[8];

	memcpy(h, inner, 32);
	sha_finish(h, p, n, 64 + n, out);
	memcpy(h, outer, 32);
	sha_finish(h, out, 32, 64 + 32, out);
}

void ref_pbkdf2_u1(const uint32_t inner[8], const uint32_t outer[8], const uint8_t *salt, size_t n,
		   uint32_t i, uint32_t u[8])
{
	uint8_t *const m = malloc(n + 4), o[32];

	if (!m)
		abort();
	if (n)
		memcpy(m, salt, n);
	put_be32(m + n, i);
	hmac(inner, outer, m, n + 4, o);
	free(m);
	for (int j = 0; j < 8; j++)
		u[j] = be32(o + 4 * j);
}

void ref_pbkdf2(const uint8_t *pass, size_t npass, const uint8_t *salt, size_t nsalt,
		uint32_t iterations, uint8_t *out, size_t nout)
{
	uint32_t inner[8], outer[8], w[8];

	ref_hmac_setup(pass, npass, inner, outer);
	for (uint32_t i = 1; nout; i++) {
		const size_t m = nout < 32 ? nout : 32;
		uint8_t u[32], t[32];

		ref_pbkdf2_u1(inner, outer, salt, nsalt, i, w);
		for (int j = 0; j < 8; j++)
			put_be32(u + 4 * j, w[j]);
		memcpy(t, u, 32);
		for (uint32_t k = 1; k < iterations; k++) {
			hmac(inner, outer, u, 32, u);
			for (int j = 0; j < 32; j++)
				t[j] ^= u[j];
		}
		memcpy(out, t, m);
		out += m;
		nout -= m;
	}
}
