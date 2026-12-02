// SPDX-License-Identifier: GPL-2.0
/*
 * One-core baselines in C for the compiler's vectoriser.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <stddef.h>

#define M 32

void dp_base_daxpy(double *restrict y, const double *restrict x, double a, size_t n)
{
	for (size_t i = 0; i < n; i++)
		y[i] += a * x[i];
}

void dp_base_dgemm(double *restrict c, const double *restrict a, const double *restrict b)
{
	for (int i = 0; i < M; i += 4)
		for (int j = 0; j < M; j += 8) {
			double s[4][8];

			for (int r = 0; r < 4; r++)
				for (int v = 0; v < 8; v++)
					s[r][v] = c[(i + r) * M + j + v];
			for (int k = 0; k < M; k++)
#pragma GCC unroll 4
				for (int r = 0; r < 4; r++) {
					const double x = a[(i + r) * M + k];

#pragma GCC ivdep
					for (int v = 0; v < 8; v++)
						s[r][v] += x * b[k * M + j + v];
				}
			for (int r = 0; r < 4; r++)
				for (int v = 0; v < 8; v++)
					c[(i + r) * M + j + v] = s[r][v];
		}
}
