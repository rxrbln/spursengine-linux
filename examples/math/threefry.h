/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Threefry4x32-20, the counter based generator of Salmon, Moraes, Dror and
 * Shaw, "Parallel random numbers: as easy as 1, 2, 3" (SC11): 128-bit key
 * and counter to 4 random words with add, rotate and xor only. TF_T is
 * the word type (scalar or vector), TF_ROT(x, n) rotates left.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef THREEFRY_H
#define THREEFRY_H

#define TF_MIX(a, b, r) x[a] += x[b]; x[b] = TF_ROT(x[b], r) ^ x[a];
#define TF_EVEN(r, s) TF_MIX(0, 1, r) TF_MIX(2, 3, s)
#define TF_ODD(r, s) TF_MIX(0, 3, r) TF_MIX(2, 1, s)
#define TF_ROUNDS_A TF_EVEN(10, 26) TF_ODD(11, 21) TF_EVEN(13, 27) TF_ODD(23, 5)
#define TF_ROUNDS_B TF_EVEN(6, 20) TF_ODD(17, 11) TF_EVEN(25, 10) TF_ODD(18, 20)
/* ks: the 4 key words and their parity with 0x1bd11bda */
#define TF_KEY(n) \
	x[0] += ks[(n) % 5]; x[1] += ks[(n + 1) % 5]; x[2] += ks[(n + 2) % 5]; x[3] += ks[(n + 3) % 5] + (n);

/* x: counter in, random words out */
static inline __attribute__((always_inline)) void threefry4x32(TF_T x[4], const TF_T ks[5])
{
	TF_KEY(0)
	TF_ROUNDS_A
	TF_KEY(1)
	TF_ROUNDS_B
	TF_KEY(2)
	TF_ROUNDS_A
	TF_KEY(3)
	TF_ROUNDS_B
	TF_KEY(4)
	TF_ROUNDS_A
	TF_KEY(5)
}

#endif
