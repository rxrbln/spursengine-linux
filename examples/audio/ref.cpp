// SPDX-License-Identifier: GPL-2.0
/*
 * Partitioned convolution and panner in plain C++ float loops.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <algorithm>
#include "ref.hpp"
#include "surround.h"

enum { B = SUR_BLOCK, N = SUR_FFT };

RefConv::RefConv(size_t v, size_t p, const float *f, const float *t)
	: parts(p), voices(v), filters(f), twiddles(t), fdl(v * p * N), prev(v * B), sum(2 * N), diff(2 * N), work(4 * N)
{
}

static void pass(const float *__restrict xr, const float *__restrict xi, float *__restrict yr, float *__restrict yi,
		 const float *__restrict tw, size_t s)
{
	for (size_t p = 0; p < N / 4 / s; p++) {
		const float w1r = tw[p * s], w1i = tw[N / 4 + p * s], w2r = tw[2 * N / 4 + p * s];
		const float w2i = tw[3 * N / 4 + p * s], w3r = tw[4 * N / 4 + p * s], w3i = tw[5 * N / 4 + p * s];

#pragma GCC ivdep
		for (size_t q = 0; q < s; q++) {
			const size_t i = p * s + q, o = 4 * p * s + q;
			const float ar = xr[i], ai = xi[i], br = xr[i + N / 4], bi = xi[i + N / 4];
			const float cr = xr[i + N / 2], ci = xi[i + N / 2], dr = xr[i + 3 * N / 4], di = xi[i + 3 * N / 4];
			const float apr = ar + cr, api = ai + ci, amr = ar - cr, ami = ai - ci;
			const float bpr = br + dr, bpi = bi + di, bmr = br - dr, bmi = bi - di;
			const float r1 = amr + bmi, i1 = ami - bmr, r2 = apr - bpr, i2 = api - bpi;
			const float r3 = amr - bmi, i3 = ami + bmr;

			yr[o] = apr + bpr;
			yi[o] = api + bpi;
			yr[o + s] = r1 * w1r - i1 * w1i;
			yi[o + s] = r1 * w1i + i1 * w1r;
			yr[o + 2 * s] = r2 * w2r - i2 * w2i;
			yi[o + 2 * s] = r2 * w2i + i2 * w2r;
			yr[o + 3 * s] = r3 * w3r - i3 * w3i;
			yi[o + 3 * s] = r3 * w3i + i3 * w3r;
		}
	}
}

/* work[0 .. 2N]: scratch; re and im are overwritten with the spectrum */
void RefConv::fft(float *re, float *im)
{
	float *a = &work[0], *b = &work[N];

	pass(re, im, a, b, twiddles, 1);
	pass(a, b, re, im, twiddles, 4);
	pass(re, im, a, b, twiddles, 16);
	pass(a, b, re, im, twiddles, 64);
	pass(re, im, a, b, twiddles, 256);
	std::copy_n(a, N, re);
	std::copy_n(b, N, im);
}

void RefConv::begin()
{
	std::fill(sum.begin(), sum.end(), 0.f);
	std::fill(diff.begin(), diff.end(), 0.f);
	moved = false;
}

static void mac(float *__restrict y, const float *__restrict x, const float *__restrict h, float sign)
{
	const float dc = y[0] + sign * x[0] * h[0], ny = y[B] + sign * x[B] * h[B];

#pragma GCC ivdep
	for (size_t k = 0; k < B; k++) {
		y[k] += sign * (x[k] * h[k] - x[B + k] * h[B + k]);
		y[B + k] += sign * (x[k] * h[B + k] + x[B + k] * h[k]);
	}
	y[0] = dc;
	y[B] = ny;
}

void RefConv::input(size_t v, size_t n, const float *const *in, const float *g0, const float *g1)
{
	float *re = &work[2 * N], *im = &work[3 * N];
	float *x = &fdl[(v * parts + slot) * N], *x2 = n > 1 ? x + parts * N : nullptr;

	std::fill_n(im, N, 0.f);
	for (size_t j = 0; j < n; j++) {
		float *p = &prev[(v + j) * B], *z = j ? im : re;
		const float d = (g1[j] - g0[j]) / B;

		std::copy_n(p, B, z);
		for (int i = 0; i < B; i++)
			p[i] = z[B + i] = in[j][i] * (g0[j] + d * i);
	}
	fft(re, im);
	for (int k = 1; k < B; k++) {
		x[k] = (re[k] + re[N - k]) / 2;
		x[B + k] = (im[k] - im[N - k]) / 2;
	}
	x[0] = re[0], x[B] = re[B];
	if (x2) {
		for (int k = 1; k < B; k++) {
			x2[k] = (im[k] + im[N - k]) / 2;
			x2[B + k] = (re[N - k] - re[k]) / 2;
		}
		x2[0] = im[0], x2[B] = im[B];
	}
}

void RefConv::convolve(size_t v, uint32_t dir0, uint32_t dir1)
{
	for (size_t k = 0; k < parts; k++) {

		const float *xk = &fdl[(v * parts + (slot + parts - k) % parts) * N];

		for (int e = 0; e < 2; e++) {
			const float *h1 = filters + ((dir1 * parts + k) * 2 + e) * N;

			mac(&sum[e * N], xk, h1, 1);
			if (dir0 != dir1) {
				mac(&diff[e * N], xk, h1, -1);
				mac(&diff[e * N], xk, filters + ((dir0 * parts + k) * 2 + e) * N, 1);
			}
		}
	}
	moved |= dir0 != dir1;
}

void RefConv::end(float *left, float *right)
{
	float *re = &work[2 * N], *im = &work[3 * N];

	for (int m = 0; m <= (int)moved; m++) {
		const float *l = m ? &diff[0] : &sum[0], *r = l + N;

		for (int k = 1; k < B; k++) {
			re[k] = l[k] - r[B + k], im[k] = l[B + k] + r[k];
			re[N - k] = l[k] + r[B + k], im[N - k] = r[k] - l[B + k];
		}
		re[0] = l[0], im[0] = r[0], re[B] = l[B], im[B] = r[B];
		fft(im, re);
		for (int i = 0; i < B; i++) {
			const float w = m ? 1 - (i + 0.5f) / B : 1;

			left[i] = w * re[B + i] + (m ? left[i] : 0);
			right[i] = w * im[B + i] + (m ? right[i] : 0);
		}
	}
	slot = (slot + 1) % parts;
}

void ref_pan(float *const *out, size_t channels, const float *in, const float *g0, const float *g1)
{
	for (size_t c = 0; c < channels; c++) {
		float *__restrict o = out[c];
		const float g = g0[c], d = (g1[c] - g0[c]) / B;

		for (int i = 0; i < B; i++)
			o[i] += in[i] * (g + d * i);
	}
}
