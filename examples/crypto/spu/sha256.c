/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SHA-256 (FIPS 180-4) of 4 independent messages side by side, any number of
 * messages of any length: a lane that ends takes the next message.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_crypto.h"

#define LBUF 8192	/* DMA piece, two per lane */
#define MSGS 64		/* descriptors per DMA */
#define TAG_MSG 20

static const uint32_t K[64] __attribute__((aligned(16))) = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
	0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
	0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
	0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
	0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
	0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
	0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
	0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

/* rotate right by n is rotate left by 32 - n */
#define ROR(x, n)	spu_rl(x, 32 - (n))
#define XOR3(a, b, c)	spu_xor(spu_xor(a, b), c)
#define S0(x)		XOR3(ROR(x, 2), ROR(x, 13), ROR(x, 22))
#define S1(x)		XOR3(ROR(x, 6), ROR(x, 11), ROR(x, 25))
#define s0(x)		XOR3(ROR(x, 7), ROR(x, 18), spu_rlmask(x, -3))
#define s1(x)		XOR3(ROR(x, 17), ROR(x, 19), spu_rlmask(x, -10))

#define ROUND(a, b, c, d, e, f, g, h, i) do {						\
	const vu32 kw = spu_add(spu_splats(K[r + (i)]), w[i]);				\
	const vu32 t = spu_add(spu_add(h, kw), spu_add(S1(e), spu_sel(g, f, e)));	\
	d = spu_add(d, t);								\
	h = spu_add(t, spu_add(S0(a), spu_sel(a, c, spu_xor(a, b))));			\
} while (0)

#define SCHED(i) w[i] = spu_add(spu_add(w[i], s0(w[((i) + 1) & 15])),			\
				spu_add(w[((i) + 9) & 15], s1(w[((i) + 14) & 15])))

void sha256_rounds(vu32 state[8], vu32 w[16])
{
	vu32 a = state[0], b = state[1], c = state[2], d = state[3];
	vu32 e = state[4], f = state[5], g = state[6], h = state[7];

#pragma GCC unroll 4
	for (int r = 0; r < 64; r += 16) {
		if (r) {
#pragma GCC unroll 16
			for (int i = 0; i < 16; i++)
				SCHED(i);
		}
#pragma GCC unroll 2
		for (int i = 0; i < 16; i += 8) {
			ROUND(a, b, c, d, e, f, g, h, i);
			ROUND(h, a, b, c, d, e, f, g, i + 1);
			ROUND(g, h, a, b, c, d, e, f, i + 2);
			ROUND(f, g, h, a, b, c, d, e, i + 3);
			ROUND(e, f, g, h, a, b, c, d, i + 4);
			ROUND(d, e, f, g, h, a, b, c, i + 5);
			ROUND(c, d, e, f, g, h, a, b, i + 6);
			ROUND(b, c, d, e, f, g, h, a, i + 7);
		}
	}
	state[0] = spu_add(state[0], a);
	state[1] = spu_add(state[1], b);
	state[2] = spu_add(state[2], c);
	state[3] = spu_add(state[3], d);
	state[4] = spu_add(state[4], e);
	state[5] = spu_add(state[5], f);
	state[6] = spu_add(state[6], g);
	state[7] = spu_add(state[7], h);
}

void sha256_x4(vu32 state[8], const vu32 *p0, const vu32 *p1, const vu32 *p2, const vu32 *p3,
	       unsigned int blocks)
{
	for (; blocks; blocks--, p0 += 4, p1 += 4, p2 += 4, p3 += 4) {
		vu32 w[16];

#pragma GCC unroll 4
		for (int i = 0; i < 4; i++) {
			w[4 * i] = p0[i];
			w[4 * i + 1] = p1[i];
			w[4 * i + 2] = p2[i];
			w[4 * i + 3] = p3[i];
			transpose(&w[4 * i], &w[4 * i + 1], &w[4 * i + 2], &w[4 * i + 3]);
		}
		sha256_rounds(state, w);
	}
}

struct lane {
	struct sha_msg m;
	vu32 pad[8];
	vu32 out[2];
	uint64_t ea, out_ea;	/* next DMA, result */
	uint64_t rem;		/* bytes not requested yet */
	unsigned int len[2];	/* bytes in each buffer */
	unsigned int cur;
	unsigned int tail;	/* pad blocks to come */
	const vu32 *p;
	unsigned int left;	/* blocks at p */
	int active;
};

static vu8 buf[4][2][LBUF / 16] __attribute__((aligned(128)));
static struct sha_msg msgs[MSGS] __attribute__((aligned(128)));
static struct lane lane[4] __attribute__((aligned(128)));
static uint64_t msg_ea;
static uint32_t msg_left, msg_pos, msg_have;

static void fetch(unsigned int l, unsigned int b)
{
	struct lane *const s = &lane[l];
	const unsigned int n = s->rem < LBUF ? s->rem : LBUF;

	s->len[b] = n;
	if (n)
		mfc_get(buf[l][b], s->ea, (n + 15) & ~15u, 2 * l + b, 0, 0);
	s->ea += n;
	s->rem -= n;
}

/* the message end in a block of its own: data, 0x80, zeros, bit count */
static void make_pad(struct lane *s, const vu8 *src, unsigned int n)
{
	const uint64_t bits = (s->m.before + s->m.bytes) << 3;
	const unsigned int blocks = n < 56 ? 1 : 2;
	unsigned int i;

	for (i = 0; i < 8; i++)
		s->pad[i] = spu_splats(0u);
	for (i = 0; i < n / 16; i++)
		s->pad[i] = (vu32)src[i];
	if (n & 15)
		s->pad[i] = (vu32)spu_and(src[i], spu_slqwbyte(spu_splats((unsigned char)0xff), 16 - (n & 15)));
	s->pad[i] = (vu32)spu_insert((unsigned char)0x80, (vu8)s->pad[i], n & 15);
	s->pad[4 * blocks - 1] = spu_insert((uint32_t)(bits >> 32), s->pad[4 * blocks - 1], 2);
	s->pad[4 * blocks - 1] = spu_insert((uint32_t)bits, s->pad[4 * blocks - 1], 3);
	s->tail = blocks;
}

/* blocks of buffer b; the buffer with the end of a message also gives the pad blocks */
static void use(unsigned int l, unsigned int b)
{
	struct lane *const s = &lane[l];
	const unsigned int n = s->len[b];

	if (n)
		dma_wait(1 << (2 * l + b));
	s->cur = b;
	s->p = (const vu32 *)buf[l][b];
	s->left = n / 64;
	if (!s->rem && !s->len[b ^ 1] && s->m.last)
		make_pad(s, buf[l][b] + n / 64 * 4, n & 63);
}

static int next_msg(unsigned int l, vu32 state[8])
{
	struct lane *const s = &lane[l];
	unsigned int i;

	if (msg_pos == msg_have) {
		if (!msg_left)
			return 0;
		msg_have = msg_left < MSGS ? msg_left : MSGS;
		mfc_get(msgs, msg_ea, msg_have * sizeof(*msgs), TAG_MSG, 0, 0);
		dma_wait(1 << TAG_MSG);
		msg_left -= msg_have;
		msg_pos = 0;
		msg_ea += msg_have * sizeof(*msgs);
	}
	s->m = msgs[msg_pos];
	s->out_ea = msg_ea - (msg_have - msg_pos) * sizeof(*msgs) + __builtin_offsetof(struct sha_msg, state);
	msg_pos++;
	for (i = 0; i < 8; i++)
		state[i] = spu_insert(s->m.state[i], state[i], l);
	s->ea = s->m.ea;
	s->rem = s->m.bytes;
	s->tail = 0;
	s->active = 1;
	fetch(l, 0);
	fetch(l, 1);
	use(l, 0);
	return 1;
}

/* more blocks for a lane whose blocks are used up */
static void advance(unsigned int l, vu32 state[8])
{
	struct lane *const s = &lane[l];

	while (!s->left) {
		const unsigned int b = s->cur;

		if (s->active && s->len[b ^ 1]) {
			fetch(l, b);
			use(l, b ^ 1);
		} else if (s->active && s->tail) {
			s->p = s->pad;
			s->left = s->tail;
			s->tail = 0;
		} else {
			if (s->active) {
				dma_wait(1 << (8 + l));
				for (unsigned int i = 0; i < 8; i++)
					((uint32_t *)s->out)[i] = spu_extract(state[i], l);
				mfc_put(s->out, s->out_ea, 32, 8 + l, 0, 0);
				s->active = 0;
			}
			if (!next_msg(l, state)) {
				s->p = (const vu32 *)buf[l][0];
				return;
			}
		}
	}
}

void sha256_job(uint64_t ea, uint32_t count)
{
	vu32 state[8];
	unsigned int l, i;

	msg_ea = ea;
	msg_left = count;
	msg_pos = msg_have = 0;
	for (i = 0; i < 8; i++)
		state[i] = spu_splats(0u);
	for (l = 0; l < 4; l++)
		lane[l].active = lane[l].left = 0;
	for (;;) {
		unsigned int n = LBUF / 64, any = 0;

		for (l = 0; l < 4; l++) {
			if (!lane[l].left)
				advance(l, state);
			if (lane[l].active) {
				any = 1;
				if (lane[l].left < n)
					n = lane[l].left;
			}
		}
		if (!any)
			break;
		/* idle lanes hash their buffer, nobody reads the result */
		sha256_x4(state, lane[0].p, lane[1].p, lane[2].p, lane[3].p, n);
		for (l = 0; l < 4; l++)
			if (lane[l].active) {
				lane[l].p += 4 * n;
				lane[l].left -= n;
			}
	}
	dma_wait(0xf00);
}
