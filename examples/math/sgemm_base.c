// SPDX-License-Identifier: GPL-2.0
/*
 * One-core baseline: the same 64x64 tiles as the SPE, in C for the
 * compiler's vectoriser.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define T 64

void sgemm_base_tile(float *restrict c, const float *restrict a, const float *restrict b)
{
	for (int i = 0; i < T; i += 4)
		for (int j = 0; j < T; j += 16) {
			float s[4][16];

			for (int r = 0; r < 4; r++)
				for (int v = 0; v < 16; v++)
					s[r][v] = c[(i + r) * T + j + v];
			for (int k = 0; k < T; k++)
#pragma GCC unroll 4
				for (int r = 0; r < 4; r++) {
					const float x = a[(i + r) * T + k];

#pragma GCC ivdep
					for (int v = 0; v < 16; v++)
						s[r][v] += x * b[k * T + j + v];
				}
			for (int r = 0; r < 4; r++)
				for (int v = 0; v < 16; v++)
					c[(i + r) * T + j + v] = s[r][v];
		}
}

/* plain i, k, j loops over the tile */
void sgemm_base_simple(float *restrict c, const float *restrict a, const float *restrict b)
{
	for (int i = 0; i < T; i++)
		for (int k = 0; k < T; k++)
			for (int j = 0; j < T; j++)
				c[i * T + j] += a[i * T + k] * b[k * T + j];
}
