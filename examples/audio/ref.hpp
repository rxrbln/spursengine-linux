/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The same partitioned convolution and panner in plain C++ for one x86
 * core, the speed comparison (compiled with REFFLAGS, see the Makefile).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef REF_HPP
#define REF_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

struct RefConv {
	size_t parts, voices, slot = 0;
	const float *filters;		/* as on the card, host byte order */
	const float *twiddles;
	std::vector<float> fdl;		/* [voice][partition][1024] */
	std::vector<float> prev;	/* [voice][512]: last faded input */
	std::vector<float> sum, diff, work;
	bool moved = false;

	RefConv(size_t voices, size_t parts, const float *filters, const float *twiddles);
	void begin();
	/* faded input of voices v .. v + n, n 1 or 2, into their delay lines: one FFT */
	void input(size_t v, size_t n, const float *const *in, const float *g0, const float *g1);
	void convolve(size_t v, uint32_t dir0, uint32_t dir1);
	void end(float *left, float *right);
	void fft(float *re, float *im);
};

void ref_pan(float *const *out, size_t channels, const float *in, const float *g0, const float *g1);

#endif
