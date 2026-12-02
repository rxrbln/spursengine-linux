// SPDX-License-Identifier: GPL-2.0
/*
 * Plain C++ float loops for one x86 core, vectorised by the compiler.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <cmath>
#include "ref.hpp"

void ref_forces(size_t n, const float *x, const float *y, const float *z, const float *m, float eps2,
		float *ax, float *ay, float *az)
{
	const size_t block = 1024;	/* sources in the L1 cache */

	for (size_t i = 0; i < n; i++)
		ax[i] = ay[i] = az[i] = 0;
	for (size_t b = 0; b < n; b += block) {
		const size_t e = b + block < n ? b + block : n;

		for (size_t i = 0; i < n; i++) {
			float sx = 0, sy = 0, sz = 0;

			for (size_t j = b; j < e; j++) {
				const float dx = x[j] - x[i], dy = y[j] - y[i], dz = z[j] - z[i];
				const float r = 1 / std::sqrt(dx * dx + dy * dy + dz * dz + eps2);
				const float k = m[j] * r * r * r;

				sx += k * dx;
				sy += k * dy;
				sz += k * dz;
			}
			ax[i] += sx;
			ay[i] += sy;
			az[i] += sz;
		}
	}
}

static inline void row(size_t nx, const float *__restrict const *s, float *__restrict const *d,
		       const uint32_t *__restrict solid, float omega, float gx, float gy)
{
#pragma GCC ivdep
	for (size_t x = 0; x < nx; x++) {
		const float f0 = s[0][x], f1 = s[1][x], f2 = s[2][x], f3 = s[3][x], f4 = s[4][x];
		const float f5 = s[5][x], f6 = s[6][x], f7 = s[7][x], f8 = s[8][x];
		const float dr = f0 + f1 + f2 + f3 + f4 + f5 + f6 + f7 + f8, rho = 1 + dr, inv = 1 / rho;
		const float ux = (f1 - f3 + f5 - f6 - f7 + f8) * inv + gx;
		const float uy = (f2 - f4 + f5 + f6 - f7 - f8) * inv + gy;
		const float q = 1.5f * (ux * ux + uy * uy), o = 1 - omega, p = ux + uy, m = uy - ux;
		const float w0 = omega * 4 / 9, w1 = omega / 9, w5 = omega / 36;
		const float a = dr - rho * q, b = 3 * rho, c = 4.5f * rho;
		const bool wall = solid[x];

		d[0][x] = wall ? f0 : o * f0 + w0 * a;
		d[1][x] = wall ? f3 : o * f1 + w1 * (a + b * ux + c * ux * ux);
		d[3][x] = wall ? f1 : o * f3 + w1 * (a - b * ux + c * ux * ux);
		d[2][x] = wall ? f4 : o * f2 + w1 * (a + b * uy + c * uy * uy);
		d[4][x] = wall ? f2 : o * f4 + w1 * (a - b * uy + c * uy * uy);
		d[5][x] = wall ? f7 : o * f5 + w5 * (a + b * p + c * p * p);
		d[7][x] = wall ? f5 : o * f7 + w5 * (a - b * p + c * p * p);
		d[6][x] = wall ? f8 : o * f6 + w5 * (a + b * m + c * m * m);
		d[8][x] = wall ? f6 : o * f8 + w5 * (a - b * m + c * m * m);
	}
}

void ref_lbm(size_t nx, size_t ny, size_t stride, const float *f, float *g, const uint32_t *solid, float omega,
	     float gx, float gy)
{
	static const int cx[9] = { 0, 1, 0, -1, 0, 1, -1, -1, 1 }, cy[9] = { 0, 0, 1, 0, -1, 1, 1, -1, -1 };

	for (size_t y = 0; y < ny; y++) {
		const float *s[9], *e[9];
		float *d[9], *de[9], first[9], last[9], out[9];

		for (int i = 0; i < 9; i++) {
			const float *r = f + ((y + ny - cy[i]) % ny * 9 + i) * stride;

			s[i] = r + 1 - cx[i];
			first[i] = r[(nx - cx[i]) % nx];
			last[i] = r[(2 * nx - 1 - cx[i]) % nx];
			d[i] = g + (y * 9 + i) * stride + 1;
		}
		row(nx - 2, s, d, solid + y * nx + 1, omega, gx, gy);
		/* the first and last cell: periodic neighbours */
		for (int i = 0; i < 9; i++)
			e[i] = first + i, de[i] = out + i;
		row(1, e, de, solid + y * nx, omega, gx, gy);
		for (int i = 0; i < 9; i++)
			g[(y * 9 + i) * stride] = out[i], e[i] = last + i;
		row(1, e, de, solid + y * nx + nx - 1, omega, gx, gy);
		for (int i = 0; i < 9; i++)
			g[(y * 9 + i) * stride + nx - 1] = out[i];
	}
}
