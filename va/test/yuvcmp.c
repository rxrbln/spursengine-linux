// SPDX-License-Identifier: GPL-2.0
/*
 * Compare two raw I420 / NV12 files picture by picture:
 *   yuvcmp width height a.yuv b.yuv
 * prints identical pictures, the largest difference and the lowest PSNR.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
	size_t fs, n = 0, same = 0, i;
	int maxd = 0;
	double minpsnr = 99;
	unsigned char *a, *b;
	FILE *fa, *fb;

	if (argc != 5) {
		fprintf(stderr, "usage: yuvcmp width height a.yuv b.yuv\n");
		return 2;
	}
	fs = (size_t)atoi(argv[1]) * atoi(argv[2]) * 3 / 2;
	fa = fopen(argv[3], "rb");
	fb = fopen(argv[4], "rb");
	a = malloc(fs);
	b = malloc(fs);
	if (!fs || !fa || !fb || !a || !b) {
		perror("yuvcmp");
		return 2;
	}
	while (fread(a, 1, fs, fa) == fs && fread(b, 1, fs, fb) == fs) {
		double mse = 0;

		n++;
		if (!memcmp(a, b, fs)) {
			same++;
			continue;
		}
		for (i = 0; i < fs; i++) {
			int d = abs(a[i] - b[i]);

			maxd = d > maxd ? d : maxd;
			mse += d * d;
		}
		mse /= fs;
		if (10 * log10(255.0 * 255 / mse) < minpsnr)
			minpsnr = 10 * log10(255.0 * 255 / mse);
	}
	printf("%zu pictures: %zu identical, max difference %d, min PSNR %.1f dB\n", n, same, maxd, minpsnr);
	return n ? 0 : 1;
}
