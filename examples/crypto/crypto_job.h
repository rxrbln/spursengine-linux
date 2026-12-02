/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Job blocks shared by the host and the SPU program; all fields big-endian.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef CRYPTO_JOB_H
#define CRYPTO_JOB_H

#include <stdint.h>

enum {
	JOB_CHACHA20 = 1,	/* iv = state words 12..15: LE counter, 12 byte nonce */
	JOB_AES128_CTR = 2,	/* iv = first counter block, 128 bit big-endian */
	JOB_SHA256 = 3,		/* ea = sha_msg[count] */
	JOB_PBKDF2 = 4,		/* ea = kdf_lane[count], iterations 2..iterations */
};

/* the data is processed in place; ea is 16 byte aligned, the memory behind it padded to 16 */
struct crypto_job {
	uint32_t op, iterations;
	uint64_t ea;
	uint64_t count;		/* bytes or array entries */
	uint64_t result_ea;
	uint8_t key[32];
	uint8_t iv[16];
	uint32_t seq;		/* written to the interrupting mailbox at the end */
	uint32_t pad[11];
};

struct crypto_result {
	uint32_t seq;
	uint32_t ticks;		/* decrementer, whole job */
	uint32_t wait;		/* of it waiting for DMA */
	uint32_t pad[29];
};

/* a message or one piece of it; pieces other than the last are multiples of 64 bytes */
struct sha_msg {
	uint64_t ea, bytes;
	uint64_t before;	/* bytes hashed in earlier pieces */
	uint32_t last, pad;
	uint32_t state[8];	/* in: chaining value, out: the new one or the digest */
};

/* one 32 byte block T of one key derivation */
struct kdf_lane {
	uint32_t inner[8], outer[8];	/* HMAC states behind the ipad / opad block */
	uint32_t u[8];			/* U1 */
	uint32_t t[8];			/* in: U1, out: T */
};

#endif
