/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Host memory mirrored in card memory for PS3 SPU programs, byte swapped by
 * element size as the big-endian PPU side would have it.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef MIRROR_HPP
#define MIRROR_HPP

#include <new>
#include "ps3spe.hpp"

static void swap_copy(uint8_t *d, const uint8_t *s, size_t n, unsigned int el)
{
	size_t i;

	if (el == 1) {
		memcpy(d, s, n);
	} else if (el == 2) {
		for (i = 0; i < n; i += 2) {
			uint16_t v;

			memcpy(&v, s + i, 2);
			v = __builtin_bswap16(v);
			memcpy(d + i, &v, 2);
		}
	} else {
		for (i = 0; i < n; i += el)
			for (unsigned int k = 0; k < el; k++)
				d[i + k] = s[i + el - 1 - k];
	}
}

/* host memory for transfers: 128 byte aligned, which libspurs passes on without a bounce copy */
template <class T> struct Align128 {
	using value_type = T;
	Align128() = default;
	template <class U> Align128(const Align128<U> &) {}
	T *allocate(size_t n)
	{
		void *p = aligned_alloc(128, (n * sizeof(T) + 127) & ~(size_t)127);

		if (!p)
			throw std::bad_alloc();
		return (T *)p;
	}
	void deallocate(T *p, size_t) { free(p); }
	template <class U> bool operator==(const Align128<U> &) const { return true; }
	template <class U> bool operator!=(const Align128<U> &) const { return false; }
};
typedef std::vector<uint8_t, Align128<uint8_t>> Bytes;

static double up_s, down_s;

/* host memory at ptr as the SPEs see it, the EA at the same 128 byte phase */
struct Region {
	uint8_t *ptr;
	size_t size;
	unsigned int el, phase;
	Buf buf;
	std::vector<uint8_t> shadow;	/* card contents in host byte order */
	bool valid = false;

	Region(Card &c, void *p, size_t n, unsigned int e)
		: ptr((uint8_t *)p), size(n), el(e), phase((uintptr_t)p & 127), buf(c, n + phase), shadow(n) {}
	uint32_t ea() const { return buf.ea + phase; }
	void up()
	{
		if (valid && !memcmp(shadow.data(), ptr, size))
			return;
		const double t = now_s();
		std::vector<uint8_t> t0(buf.size);

		memcpy(shadow.data(), ptr, size);
		swap_copy(t0.data() + phase, ptr, size, el);
		buf.write(t0.data(), buf.size);
		valid = true;
		up_s += now_s() - t;
	}
	void down()
	{
		const double t = now_s();
		std::vector<uint8_t> t0(buf.size);

		buf.read(t0.data(), buf.size);
		swap_copy(ptr, t0.data() + phase, size, el);
		memcpy(shadow.data(), ptr, size);
		down_s += now_s() - t;
	}
};

template <class T> static void sw(T &v)
{
	uint8_t t[sizeof(T)];

	swap_copy(t, (const uint8_t *)&v, sizeof(T), sizeof(T));
	memcpy(&v, t, sizeof(T));
}

/* the 32 bit words [a, b) */
template <class A, class B> static void sw32(A *a, B *b)
{
	for (uint32_t *p = (uint32_t *)a; p < (uint32_t *)b; p++)
		sw(*p);
}

template <class T, size_t N> static inline void swa(T (&v)[N])
{
	for (T &x : v)
		sw(x);
}

#endif
