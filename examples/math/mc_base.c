// SPDX-License-Identifier: GPL-2.0
/*
 * One-core baseline: the SPE program's algorithm in C for the compiler's
 * vectoriser, LANES counters side by side.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <stdint.h>
#include <string.h>

#define LANES 64
#define N for (int i = 0; i < LANES; i++)

typedef uint32_t v4 __attribute__((vector_size(16)));
#define TF_T v4
#define TF_ROT(x, n) ((x) << (n) | (x) >> (32 - (n)))
#include "threefry.h"

static void words(uint32_t out[4][LANES], const uint32_t key[4], uint64_t block)
{
	v4 ks[5], x[4];

	for (int k = 0; k < 4; k++)
		ks[k] = (v4) { key[k], key[k], key[k], key[k] };
	ks[4] = ks[0] ^ ks[1] ^ ks[2] ^ ks[3] ^ 0x1bd11bda;
	for (int i = 0; i < LANES; i += 4, block += 4) {
		x[0] = (v4) { block, block + 1, block + 2, block + 3 };
		x[1] = (v4) { block >> 32, (block + 1) >> 32, (block + 2) >> 32, (block + 3) >> 32 };
		x[2] = x[3] = (v4) {};
		threefry4x32(x, ks);
		for (int p = 0; p < 4; p++)
			memcpy(out[p] + i, x + p, 16);
	}
}

static inline float from_bits(uint32_t u)
{
	float f;

	memcpy(&f, &u, 4);
	return f;
}

static inline uint32_t bits(float f)
{
	uint32_t u;

	memcpy(&u, &f, 4);
	return u;
}

static inline float root(float x)
{
	return __builtin_sqrtf(x);
}

static inline float ln(float u)
{
	const uint32_t b = bits(u), big = (b & 0x7fffff) > 0x3504f3;
	const float f = from_bits((b & 0x7fffff) | (big ? 0x3f000000 : 0x3f800000)) - 1, z = f * f;
	const float n = (int32_t)((b >> 23) + big) - 127;
	float p = 7.0376836292e-2f;

	p = p * f - 1.1514610310e-1f;
	p = p * f + 1.1676998740e-1f;
	p = p * f - 1.2420140846e-1f;
	p = p * f + 1.4249322787e-1f;
	p = p * f - 1.6668057665e-1f;
	p = p * f + 2.0000714765e-1f;
	p = p * f - 2.4999993993e-1f;
	p = p * f + 3.3333331174e-1f;
	return n * 0.693147181f + (f + (f * z * p - 0.5f * z));
}

static inline float expo(float x)
{
	const int32_t n = (int32_t)(x * 1.44269504f + 126.5f) - 126;
	const float r = x - n * 0.693147181f;
	float p = 1.9875691500e-4f;

	p = p * r + 1.3981999507e-3f;
	p = p * r + 8.3334519073e-3f;
	p = p * r + 4.1665795894e-2f;
	p = p * r + 1.6666665459e-1f;
	p = p * r + 5.0000001201e-1f;
	return from_bits(bits(p * r * r + r + 1) + ((uint32_t)n << 23));
}

/* blocks: a multiple of LANES, 4 paths each */
void mc_base_option(const uint32_t key[4], uint64_t block, uint64_t blocks, float s0, float k, float drift, float vol,
		    double *sum, double *sqr)
{
	*sum = *sqr = 0;
	for (; blocks; blocks -= LANES, block += LANES) {
		uint32_t x[4][LANES];
		float s = 0, q = 0;

		words(x, key, block);
		for (int p = 0; p < 4; p += 2) {
			const uint32_t *a = x[p], *b = x[p + 1];
			float r[LANES], sn[LANES], cs[LANES];

			N {
				/* signed conversion: the vectoriser has no unsigned one */
				const float u = ((int32_t)(a[i] >> 1) + 0.5f) * 0x1p-31f, l = -2 * ln(u);

				r[i] = root(l > 0 ? l : 0);
			}
			N {
				const uint32_t w = b[i], t = (w + 0x20000000) >> 30;
				const float v = (int32_t)(w - (t << 30)) * (6.28318531f * 0x1p-32f), z = v * v;
				const float si = ((-1.9515295891e-4f * z + 8.3321608736e-3f) * z - 1.6666654611e-1f) * z * v + v;
				const float co = ((2.443315711809948e-5f * z - 1.388731625493765e-3f) * z + 4.166664568298827e-2f) * z * z
					- 0.5f * z + 1;
				const uint32_t sb = t & 1 ? bits(co) : bits(si), cb = t & 1 ? bits(si) : bits(co);

				sn[i] = from_bits(sb ^ (t & 2) << 30);
				cs[i] = from_bits(cb ^ ((t + 1) & 2) << 30);
			}
			N {
				const float v = s0 * expo(drift + vol * r[i] * sn[i]) - k, w = s0 * expo(drift + vol * r[i] * cs[i]) - k;
				const float pv = v > 0 ? v : 0, pw = w > 0 ? w : 0;

				s += pv + pw;
				q += pv * pv + pw * pw;
			}
		}
		*sum += s;
		*sqr += q;
	}
}

uint64_t mc_base_pi(const uint32_t key[4], uint64_t block, uint64_t blocks)
{
	uint64_t hits = 0;

	for (; blocks; blocks -= LANES, block += LANES) {
		uint32_t x[4][LANES];
		uint32_t h = 0;

		words(x, key, block);
		for (int p = 0; p < 4; p++) {
			const uint32_t *a = x[p];

			N {
				const uint32_t u = (a[i] >> 16) * (a[i] >> 16), v = (a[i] & 0xffff) * (a[i] & 0xffff);

				h += u <= ~v;
			}
		}
		hits += h;
	}
	return hits;
}
