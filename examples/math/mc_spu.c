// SPDX-License-Identifier: GPL-2.0
/*
 * Monte Carlo with Threefry4x32-20: European call option (Box-Muller
 * normals, lognormal price), pi from exact 16-bit points, word sums.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define MATH_JOB mc_job
#include "math_spu.h"

typedef vector unsigned int vu;
typedef vector signed int vi;
typedef vector float vf;

#define TF_T vu
#define TF_ROT(x, n) spu_rl(x, n)
#include "threefry.h"

#define F(x) spu_splats(x##f)
#define MADD(a, b, c) spu_madd(a, b, c)

/* polynomials: Cephes (S. Moshier) logf, sinf, cosf, expf coefficients */
static inline vf vlog(vf u)
{
	const vu bits = (vu)u;
	vf m = (vf)spu_sel((vu)F(1.0), bits, spu_splats(0x7fffffu));
	const vu big = spu_cmpgt(m, F(1.41421356));
	const vi e = (vi)spu_rlmask(bits, -23) - (vi)big - 127;
	const vf n = spu_convtf(e, 0);
	vf f = spu_sub(spu_sel(m, spu_mul(m, F(0.5)), big), F(1.0)), z = spu_mul(f, f), p;

	p = MADD(f, F(7.0376836292e-2), F(-1.1514610310e-1));
	p = MADD(f, p, F(1.1676998740e-1));
	p = MADD(f, p, F(-1.2420140846e-1));
	p = MADD(f, p, F(1.4249322787e-1));
	p = MADD(f, p, F(-1.6668057665e-1));
	p = MADD(f, p, F(2.0000714765e-1));
	p = MADD(f, p, F(-2.4999993993e-1));
	p = MADD(f, p, F(3.3333331174e-1));
	p = MADD(spu_mul(f, z), p, spu_mul(n, F(-2.12194440e-4)));
	p = spu_nmsub(z, F(0.5), p);
	return MADD(n, F(0.693359375), spu_add(f, p));
}

static inline vf vsqrt(vf x)
{
	const vf y = spu_rsqrte(x), s = spu_mul(x, y);

	return MADD(spu_nmsub(s, s, x), spu_mul(y, F(0.5)), s);
}

/* sine and cosine of 2 pi w / 2^32 */
static inline void vsincos(vu w, vf *sn, vf *cs)
{
	const vu q = spu_rlmask(spu_add(w, 0x20000000), -30);
	const vf x = spu_mul(spu_convtf((vi)spu_sub(w, spu_sl(q, 30)), 32), F(6.28318531)), z = spu_mul(x, x);
	vf s = MADD(z, F(-1.9515295891e-4), F(8.3321608736e-3)), c = MADD(z, F(2.443315711809948e-5), F(-1.388731625493765e-3));
	const vu swap = spu_cmpeq(spu_and(q, 1), 1);

	s = MADD(z, s, F(-1.6666654611e-1));
	s = MADD(spu_mul(z, x), s, x);
	c = MADD(z, c, F(4.166664568298827e-2));
	c = MADD(spu_mul(z, z), c, spu_nmsub(z, F(0.5), F(1.0)));
	*sn = (vf)spu_xor((vu)spu_sel(s, c, swap), spu_sl(spu_and(q, 2), 30));
	*cs = (vf)spu_xor((vu)spu_sel(c, s, swap), spu_sl(spu_and(spu_add(q, 1), 2), 30));
}

static inline vf vexp(vf x)
{
	const vf t = spu_mul(x, F(1.44269504));
	const vi n = spu_convts(spu_add(t, (vf)spu_sel((vu)F(0.5), (vu)t, spu_splats(0x80000000u))), 0);
	const vf f = spu_convtf(n, 0), r = MADD(f, F(2.12194440e-4), spu_nmsub(f, F(0.693359375), x));
	vf p = MADD(r, F(1.9875691500e-4), F(1.3981999507e-3));

	p = MADD(r, p, F(8.3334519073e-3));
	p = MADD(r, p, F(4.1665795894e-2));
	p = MADD(r, p, F(1.6666665459e-1));
	p = MADD(r, p, F(5.0000001201e-1));
	p = MADD(spu_mul(r, r), p, r);
	return (vf)spu_add((vi)spu_add(p, F(1.0)), spu_sl(n, 23));
}

/* 4 random words of the 4 counters from 64-bit block on */
static inline void words(vu x[4], const vu ks[5], vu lo, vu hi)
{
	x[0] = lo + (vu) { 0, 1, 2, 3 };
	x[1] = hi;
	x[2] = x[3] = spu_splats(0u);
	threefry4x32(x, ks);
}

#define GROUPS 4	/* independent counter groups per iteration, for the latencies */

/* sums of 4 floats each, in double */
static inline vector double accumulate(vector double d, vf v)
{
	return spu_add(d, spu_add(spu_extend(v), spu_extend(spu_rlqwbyte(v, 4))));
}

static void option(struct mc_job *j, const vu ks[5], unsigned long long block, unsigned long long n)
{
	const vf s0 = spu_splats(j->s0), k = spu_splats(j->k), drift = spu_splats(j->drift), vol = spu_splats(j->vol);
	vector double sum = spu_splats(0.0), sqr = sum;

	for (; n; n -= GROUPS, block += 4 * GROUPS) {
		vf s = F(0.0), q = F(0.0);

#pragma GCC unroll 4
		for (unsigned int g = 0; g < GROUPS; g++) {
			const unsigned long long b = block + 4 * g;
			vu x[4];

			words(x, ks, spu_splats((unsigned int)b), spu_splats((unsigned int)(b >> 32)));
#pragma GCC unroll 2
			for (int p = 0; p < 4; p += 2) {
				/* |1: no logarithm of 0; truncation can make the logarithm of almost 1 positive */
				const vf l = spu_mul(vlog(spu_convtf(spu_or(x[p], 1), 32)), F(-2.0));
				const vf r = vsqrt(spu_sel(F(0.0), l, spu_cmpgt(l, F(0.0))));
				vf z[2];

				vsincos(x[p + 1], z, z + 1);
#pragma GCC unroll 2
				for (int i = 0; i < 2; i++) {
					const vf st = vexp(MADD(vol, spu_mul(r, z[i]), drift));
					const vf v = spu_msub(s0, st, k), pay = spu_sel(F(0.0), v, spu_cmpgt(v, F(0.0)));

					s = spu_add(s, pay);
					q = MADD(pay, pay, q);
				}
			}
		}
		sum = accumulate(sum, s);
		sqr = accumulate(sqr, q);
	}
	j->mean = spu_extract(sum, 0) + spu_extract(sum, 1);
	j->sqr = spu_extract(sqr, 0) + spu_extract(sqr, 1);
}

/* points (high half, low half) with x^2 + y^2 < 2^32: no carry */
static void pi(struct mc_job *j, const vu ks[5], unsigned long long block, unsigned long long n)
{
	unsigned long long hits = 16 * n;

	while (n) {
		const unsigned int m = n < 1 << 20 ? n : 1 << 20;
		vu c = spu_splats(0u);

		for (unsigned int i = 0; i < m; i += GROUPS, block += 4 * GROUPS) {
#pragma GCC unroll 4
			for (unsigned int g = 0; g < GROUPS; g++) {
				const unsigned long long b = block + 4 * g;
				vu x[4];

				words(x, ks, spu_splats((unsigned int)b), spu_splats((unsigned int)(b >> 32)));
#pragma GCC unroll 4
				for (int p = 0; p < 4; p++) {
					const vector unsigned short h = (vector unsigned short)x[p];

					c = spu_add(c, spu_genc(spu_mule(h, h), spu_mulo(h, h)));
				}
			}
		}
		hits -= spu_extract(c, 0) + (unsigned long long)spu_extract(c, 1) + spu_extract(c, 2) + spu_extract(c, 3);
		n -= m;
	}
	j->hits = hits;
}

static void sums(struct mc_job *j, const vu ks[5], unsigned long long block, unsigned long long n)
{
	vu s[4] = { spu_splats(0u), spu_splats(0u), spu_splats(0u), spu_splats(0u) };

	for (; n; n -= GROUPS, block += 4 * GROUPS) {
#pragma GCC unroll 4
		for (unsigned int g = 0; g < GROUPS; g++) {
			const unsigned long long b = block + 4 * g;
			vu x[4];

			words(x, ks, spu_splats((unsigned int)b), spu_splats((unsigned int)(b >> 32)));
#pragma GCC unroll 4
			for (int p = 0; p < 4; p++)
				s[p] = spu_add(s[p], x[p]);
		}
	}
	for (int p = 0; p < 4; p++)
		j->sum[p] = spu_extract(s[p], 0) + spu_extract(s[p], 1) + spu_extract(s[p], 2) + spu_extract(s[p], 3);
}

/* block: a multiple of 4, loops: a multiple of GROUPS */
static void run(struct mc_job *j)
{
	vu ks[5];

	for (int i = 0; i < 4; i++)
		ks[i] = spu_splats(j->key[i]);
	ks[4] = ks[0] ^ ks[1] ^ ks[2] ^ ks[3] ^ spu_splats(0x1bd11bdau);
	if (j->mode == MC_OPTION)
		option(j, ks, j->block, j->loops);
	else if (j->mode == MC_PI)
		pi(j, ks, j->block, j->loops);
	else
		sums(j, ks, j->block, j->loops);
}
