// SPDX-License-Identifier: GPL-2.0
/*
 * One-core baseline: the same Stockham radix-4 FFT on split real and
 * imaginary arrays, in C for the compiler's vectoriser.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <math.h>

/* w: n/4 x 3 pairs for each pass */
void fft_base_twiddles(float *w, unsigned int n)
{
	for (; n > 4; n /= 4)
		for (unsigned int p = 0; p < n / 4; p++)
			for (int k = 1; k < 4; k++) {
				*w++ = cos(-2 * M_PI * p * k / n);
				*w++ = sin(-2 * M_PI * p * k / n);
			}
}

static void pass4(float *restrict yr, float *restrict yi, const float *restrict xr, const float *restrict xi,
		  unsigned int n, unsigned int s, const float *w)
{
	const unsigned int h = n / 4 * s;

	for (unsigned int p = 0; p < n / 4; p++) {
		const float w1r = w[6 * p], w1i = w[6 * p + 1], w2r = w[6 * p + 2], w2i = w[6 * p + 3];
		const float w3r = w[6 * p + 4], w3i = w[6 * p + 5];
		const float *ar = xr + p * s, *ai = xi + p * s;
		float *dr = yr + 4 * p * s, *di = yi + 4 * p * s;

#pragma GCC ivdep
		for (unsigned int q = 0; q < s; q++) {
			const float pr = ar[q] + ar[q + 2 * h], pi = ai[q] + ai[q + 2 * h];
			const float mr = ar[q] - ar[q + 2 * h], mi = ai[q] - ai[q + 2 * h];
			const float qr = ar[q + h] + ar[q + 3 * h], qi = ai[q + h] + ai[q + 3 * h];
			const float nr = ar[q + h] - ar[q + 3 * h], ni = ai[q + h] - ai[q + 3 * h];
			const float t2r = pr - qr, t2i = pi - qi;
			const float t1r = mr + ni, t1i = mi - nr, t3r = mr - ni, t3i = mi + nr;

			dr[q] = pr + qr;
			di[q] = pi + qi;
			dr[q + s] = t1r * w1r - t1i * w1i;
			di[q + s] = t1r * w1i + t1i * w1r;
			dr[q + 2 * s] = t2r * w2r - t2i * w2i;
			di[q + 2 * s] = t2r * w2i + t2i * w2r;
			dr[q + 3 * s] = t3r * w3r - t3i * w3i;
			di[q + 3 * s] = t3r * w3i + t3i * w3r;
		}
	}
}

/* stride 1: the loop over p vectorises instead */
static void pass4_first(float *restrict yr, float *restrict yi, const float *restrict x, unsigned int n,
			const float *restrict w)
{
	const unsigned int h = n / 4;

#pragma GCC ivdep
	for (unsigned int p = 0; p < h; p++) {
		const float *a = x + 2 * p, *b = a + 2 * h, *c = b + 2 * h, *d = c + 2 * h;
		const float pr = a[0] + c[0], pi = a[1] + c[1], mr = a[0] - c[0], mi = a[1] - c[1];
		const float qr = b[0] + d[0], qi = b[1] + d[1], nr = b[0] - d[0], ni = b[1] - d[1];
		const float t2r = pr - qr, t2i = pi - qi;
		const float t1r = mr + ni, t1i = mi - nr, t3r = mr - ni, t3i = mi + nr;

		yr[4 * p] = pr + qr;
		yi[4 * p] = pi + qi;
		yr[4 * p + 1] = t1r * w[6 * p] - t1i * w[6 * p + 1];
		yi[4 * p + 1] = t1r * w[6 * p + 1] + t1i * w[6 * p];
		yr[4 * p + 2] = t2r * w[6 * p + 2] - t2i * w[6 * p + 3];
		yi[4 * p + 2] = t2r * w[6 * p + 3] + t2i * w[6 * p + 2];
		yr[4 * p + 3] = t3r * w[6 * p + 4] - t3i * w[6 * p + 5];
		yi[4 * p + 3] = t3r * w[6 * p + 5] + t3i * w[6 * p + 4];
	}
}

/* in, out: interleaved; work: 4 n floats */
void fft_base(float *restrict out, const float *restrict in, float *restrict work, const float *w, unsigned int n)
{
	float *xr = work, *xi = work + n, *yr = work + 2 * n, *yi = work + 3 * n, *t;
	unsigned int s = 4, m = n / 4, q;

	pass4_first(xr, xi, in, n, w);
	w += 6 * (n / 4);
	for (; m > 4; m /= 4, s *= 4) {
		pass4(yr, yi, xr, xi, m, s, w);
		w += 6 * (m / 4);
		t = xr, xr = yr, yr = t;
		t = xi, xi = yi, yi = t;
	}
	if (m == 4) {
#pragma GCC ivdep
		for (q = 0; q < s; q++) {
			const float pr = xr[q] + xr[q + 2 * s], pi = xi[q] + xi[q + 2 * s];
			const float mr = xr[q] - xr[q + 2 * s], mi = xi[q] - xi[q + 2 * s];
			const float qr = xr[q + s] + xr[q + 3 * s], qi = xi[q + s] + xi[q + 3 * s];
			const float nr = xr[q + s] - xr[q + 3 * s], ni = xi[q + s] - xi[q + 3 * s];

			out[2 * q] = pr + qr, out[2 * q + 1] = pi + qi;
			out[2 * (q + s)] = mr + ni, out[2 * (q + s) + 1] = mi - nr;
			out[2 * (q + 2 * s)] = pr - qr, out[2 * (q + 2 * s) + 1] = pi - qi;
			out[2 * (q + 3 * s)] = mr - ni, out[2 * (q + 3 * s) + 1] = mi + nr;
		}
	} else {
#pragma GCC ivdep
		for (q = 0; q < s; q++) {
			out[2 * q] = xr[q] + xr[q + s], out[2 * q + 1] = xi[q] + xi[q + s];
			out[2 * (q + s)] = xr[q] - xr[q + s], out[2 * (q + s) + 1] = xi[q] - xi[q + s];
		}
	}
}
