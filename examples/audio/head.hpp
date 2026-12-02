/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Generated head related impulse responses, horizontal plane.
 *
 * A rigid sphere (radius 8.75 cm) with ears at +-100 degrees, the model
 * of C. P. Brown and R. O. Duda, "A structural model for binaural sound
 * synthesis", IEEE Trans. Speech Audio Processing 6(5), 1998:
 * - the delay (a = radius, c = 343 m/s, phi = angle source to ear):
 *   a/c (1 - cos phi) up to 90 degrees, a/c (1 + phi - pi/2) beyond;
 * - the head shadow: a first order shelf at w0 = c/a, gain 1 at low
 *   frequencies and alpha(phi) = 1.05 + 0.95 cos(phi 180/150) at high.
 * No pinna, torso or elevation. A room is an exponentially decaying noise
 * tail from 8 ms on, different per ear and the same for all directions.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef HEAD_HPP
#define HEAD_HPP

#include <cmath>
#include <random>
#include <vector>

struct Head {
	enum { SINC = 16 };	/* half width of the fractional delay filter, the delay of the model */
	unsigned int rate;
	size_t taps;
	std::vector<double> tail[2];

	/* tail_level: RMS of the tail at its start, relative to the direct sound's peak; 0: no room */
	Head(unsigned int r, size_t n, double tail_level) : rate(r), taps(n)
	{
		std::mt19937 gen(99);
		std::normal_distribution<double> noise;
		const size_t start = rate * 0.008;

		for (auto &t : tail) {
			t.resize(n);
			/* 60 dB down at the end of the filter */
			for (size_t i = start; i < n; i++)
				t[i] = tail_level * noise(gen) * exp(-6.9 * (i - start) / (n - start));
		}
	}
	/* azimuth in degrees, left positive; ear 0 left, 1 right */
	std::vector<double> response(double az, int ear) const
	{
		const double a = 0.0875, c = 343, w0 = c / a;
		double phi = fabs(remainder(az - (ear ? -100 : 100), 360)) * M_PI / 180;
		const double t = a / c * (phi < M_PI / 2 ? 1 - cos(phi) : 1 + phi - M_PI / 2);
		const double alpha = 1.05 + 0.95 * cos(phi * 180 / 150);
		/* bilinear transform of (1 + alpha s / 2 w0) / (1 + s / 2 w0) */
		const double k = rate / w0, b0 = (1 + alpha * k) / (1 + k), b1 = (1 - alpha * k) / (1 + k);
		const double a1 = (1 - k) / (1 + k), d = SINC + t * rate;
		std::vector<double> h(taps);
		double x1 = 0, y = 0;

		for (size_t i = 0; i < taps; i++) {
			const double u = i - d;
			const double x = fabs(u) >= SINC ? 0 : (fabs(u) < 1e-9 ? 1 : sin(M_PI * u) / (M_PI * u)) *
				(0.5 + 0.5 * cos(M_PI * u / SINC));

			y = b0 * x + b1 * x1 - a1 * y;
			x1 = x;
			h[i] = y + tail[ear][i];
		}
		return h;
	}
	/* the low frequency channel: both ears alike */
	std::vector<double> lfe() const
	{
		std::vector<double> h(taps);

		h[SINC < taps ? SINC : 0] = M_SQRT1_2;
		return h;
	}
};

#endif
