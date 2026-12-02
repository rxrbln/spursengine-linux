/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Job descriptors shared by the host and the SPU programs. They are
 * big-endian in card memory: on the host the fields swap on access.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef MATH_JOB_H
#define MATH_JOB_H

#ifdef __SPU__
typedef unsigned int j32;
typedef unsigned long long j64;
typedef float jf32;
typedef double jf64;
#else
#include <cstdint>
#include <cstring>

template <typename T, typename U> class be {
	U raw;
	static U swap(U v) { return sizeof(U) == 8 ? __builtin_bswap64(v) : __builtin_bswap32(v); }
public:
	be() = default;
	be(T v) { *this = v; }
	be &operator=(T v)
	{
		memcpy(&raw, &v, sizeof(v));
		raw = swap(raw);
		return *this;
	}
	operator T() const
	{
		const U u = swap(raw);
		T v;

		memcpy(&v, &u, sizeof(v));
		return v;
	}
};

typedef be<uint32_t, uint32_t> j32;
typedef be<uint64_t, uint64_t> j64;
typedef be<float, uint32_t> jf32;
typedef be<double, uint64_t> jf64;
#endif

/* first member of every job: decrementer ticks of the whole job and of its DMA waits */
struct job_head {
	j32 seq, ticks, wait, pad;
};

#define SGEMM_TILE	64
#define SGEMM_TILE_BYTES (SGEMM_TILE * SGEMM_TILE * 4)

/* C += A B in tiles of 64x64; a SPE does every step-th C tile. loops: repeat the LS kernel only */
struct sgemm_job {
	struct job_head h;
	j64 a, b, c;
	j32 mt, nt, kt, first, step, loops;
};

/* batch transforms of n points, unit: a SPE does every step-th DMA unit */
struct fft_job {
	struct job_head h;
	j64 in, out, tw;
	j32 n, batch, tw_bytes, first, step, reps;
	j32 unit;			/* result: transforms per DMA unit */
	j32 pipelined;			/* result: double buffered */
};

/* bytes of transforms per DMA unit: as many as fit 16 KB, at least one */
static inline unsigned int fft_unit(unsigned int n)
{
	return n * 8 < 16384 ? 16384 / (n * 8) : 1;
}

enum { MC_OPTION, MC_PI, MC_WORDS };

/* Threefry4x32-20 counter {block, block >> 32, 0, 0}, 4 blocks side by side: one loop = 16 words */
struct mc_job {
	struct job_head h;
	j64 block, loops;		/* first counter, count of 4-block loops */
	j32 key[4];
	jf32 s0, k, drift, vol;		/* s0 exp(drift + vol z) */
	j32 mode, pad0;
	j32 sum[4];			/* MC_WORDS: lane sums of all words */
	j64 hits, pad1;			/* MC_PI */
	jf64 mean, sqr;			/* MC_OPTION: sums of payoff and payoff squared */
};

enum { DP_DAXPY, DP_DAXPY_LS, DP_DGEMM_LS, DP_PEAK };

struct dp_job {
	struct job_head h;
	j64 x, y;			/* DP_DGEMM_LS: a and b at x, c at y, 32x32 */
	jf64 a;
	j64 first, n;			/* elements, first a multiple of 2048 */
	j32 mode, loops;
};

/* n vectors of 4: in a[], b[], c[]; out RND_OPS vectors each */
enum { RND_ADD, RND_SUB, RND_MUL, RND_FMA, RND_DIV, RND_CGT, RND_OPS };

struct round_job {
	struct job_head h;
	j64 in, out;
	j32 n, pad;
};

#endif
