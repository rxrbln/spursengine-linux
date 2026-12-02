/* SPDX-License-Identifier: GPL-2.0 */
/*
 * WAV files: reads PCM of 16, 24 or 32 bits and 32-bit float, writes 24-bit PCM.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef WAV_HPP
#define WAV_HPP

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

struct Wav {
	unsigned int rate = 48000;
	std::vector<std::vector<float>> ch;
};

static inline Wav wav_read(const char *name)
{
	std::unique_ptr<FILE, int (*)(FILE *)> f(fopen(name, "rb"), fclose);
	unsigned char h[12], k[8];
	unsigned int fmt = 0, channels = 0, bits = 0;
	Wav w;
	auto le = [](const unsigned char *p, int n) {
		uint32_t v = 0;

		while (n--)
			v = v << 8 | p[n];
		return v;
	};
	auto fail = [&](const char *e) { throw std::runtime_error(std::string(name) + ": " + e); };

	if (!f)
		fail("can not open");
	if (fread(h, 1, 12, f.get()) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4))
		fail("not a WAV file");
	while (fread(k, 1, 8, f.get()) == 8) {
		const uint32_t size = le(k + 4, 4);

		if (!memcmp(k, "fmt ", 4) && size >= 16 && size < 4096) {
			std::vector<unsigned char> b(size + (size & 1));

			if (fread(b.data(), 1, b.size(), f.get()) != b.size())
				fail("short fmt chunk");
			fmt = le(&b[0], 2), channels = le(&b[2], 2), w.rate = le(&b[4], 4), bits = le(&b[14], 2);
			if (fmt == 0xfffe && size >= 26)
				fmt = le(&b[24], 2);
		} else if (!memcmp(k, "data", 4)) {
			const unsigned int n = bits / 8, frame = n * channels;
			std::vector<unsigned char> b;

			if (!channels || !w.rate || !((fmt == 1 && (bits == 16 || bits == 24 || bits == 32)) ||
						      (fmt == 3 && bits == 32)))
				fail("unsupported sample format");
			b.resize((size_t)frame * 4096);
			w.ch.resize(channels);
			for (uint64_t left = size / frame; left;) {
				const size_t got = fread(b.data(), frame, left < 4096 ? left : 4096, f.get());

				for (size_t i = 0; i < got * channels; i++) {
					const uint32_t v = le(&b[i * n], n) << (32 - bits);
					float s;

					if (fmt == 3)
						memcpy(&s, &v, 4);
					else
						s = (int32_t)v / 2147483648.0f;
					w.ch[i % channels].push_back(s);
				}
				if (!got)
					break;	/* streamed files have no real size */
				left -= got;
			}
			return w;
		} else if (fseek(f.get(), (long)size + (size & 1), SEEK_CUR))
			break;
	}
	fail("no sample data");
	return w;
}

/* returns the number of clipped samples */
static inline size_t wav_write(const char *name, const Wav &w)
{
	static const uint32_t masks[9] = { 0, 4, 3, 7, 0x33, 0x37, 0x3f, 0x70f, 0x63f };
	std::unique_ptr<FILE, int (*)(FILE *)> f(fopen(name, "wb"), fclose);
	const size_t channels = w.ch.size(), frames = w.ch[0].size(), bytes = frames * channels * 3;
	std::vector<unsigned char> o;
	size_t clipped = 0;
	auto put = [&](uint32_t v, int n) {
		for (; n--; v >>= 8)
			o.push_back(v);
	};
	auto tag = [&](const char *t) { o.insert(o.end(), t, t + 4); };

	if (!f || bytes > 0xfffffff0u - 60)
		throw std::runtime_error(std::string(name) + ": can not write");
	tag("RIFF"), put(60 + bytes, 4), tag("WAVE");
	tag("fmt "), put(40, 4), put(0xfffe, 2), put(channels, 2), put(w.rate, 4);
	put(w.rate * channels * 3, 4), put(channels * 3, 2), put(24, 2), put(22, 2), put(24, 2);
	put(channels < 9 ? masks[channels] : 0, 4), put(1, 2);
	for (unsigned char c : { 0, 0, 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71 })
		o.push_back(c);
	tag("data"), put(bytes, 4);
	for (size_t i = 0; i < frames; i++)
		for (size_t c = 0; c < channels; c++) {
			const double v = w.ch[c][i] * 8388608.0;

			clipped += !(fabs(v) <= 8388608);
			put((int32_t)lrint(fmin(fmax(v, -8388608), 8388607)), 3);
		}
	if (bytes & 1)
		put(0, 1);
	if (fwrite(o.data(), 1, o.size(), f.get()) != o.size() || fflush(f.get()))
		throw std::runtime_error(std::string(name) + ": write error");
	return clipped;
}

#endif
