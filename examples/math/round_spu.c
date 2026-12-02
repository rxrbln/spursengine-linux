// SPDX-License-Identifier: GPL-2.0
/*
 * Single precision operations on given operands, for the check of their
 * rounding and special values on the host.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#define MATH_JOB round_job
#include "math_spu.h"

#define VECS 256

static vector float in[VECS][3] ALIGNED, out[VECS][RND_OPS] ALIGNED;

static void run(struct round_job *j)
{
	for (unsigned int d = 0; d < j->n; d += VECS) {
		const unsigned int n = j->n - d < VECS ? j->n - d : VECS;

		dma_get(in, j->in + (unsigned long long)d * sizeof(in[0]), n * sizeof(in[0]), 0);
		dma_wait(1);
		for (unsigned int i = 0; i < n; i++) {
			const vector float a = in[i][0], b = in[i][1], c = in[i][2], r = spu_re(b);
			/* the usual division: reciprocal estimate, one Newton step, one correction */
			const vector float y = spu_madd(spu_nmsub(b, r, spu_splats(1.0f)), r, r), q = spu_mul(a, y);

			out[i][RND_ADD] = spu_add(a, b);
			out[i][RND_SUB] = spu_sub(a, b);
			out[i][RND_MUL] = spu_mul(a, b);
			out[i][RND_FMA] = spu_madd(a, b, c);
			out[i][RND_DIV] = spu_madd(spu_nmsub(b, q, a), y, q);
			out[i][RND_CGT] = (vector float)spu_cmpgt(a, b);
		}
		dma_put(out, j->out + (unsigned long long)d * sizeof(out[0]), n * sizeof(out[0]), 0);
		dma_wait(1);
	}
}
