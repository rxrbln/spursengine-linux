/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SPU side common to the image examples: local store arena, DMA and wait
 * accounting, job loop, and the row streaming of the window filters.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef IMG_SPU_H
#define IMG_SPU_H

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include "img_job.h"

#define always_inline	inline __attribute__((always_inline))
#define EA(p)		((uint64_t)(p)[0] << 32 | (p)[1])
#define RUP(x, a)	(((x) + (a) - 1) & ~((a) - 1))
#define EACH(i, n)	_Pragma("GCC unroll 16") for (i = 0; i < (n); i++)	/* fully unrolled */
#define DMA_MAX		16384u
#define TAG_MISC	31

/* local store shared out at run time by each job */
static uint8_t arena[208 * 1024] __attribute__((aligned(128)));
static uint32_t dma_wait;

static always_inline void tag_wait(uint32_t mask)
{
	const uint32_t t = spu_read_decrementer();

	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
	dma_wait += t - spu_read_decrementer();
}

static inline void get_any(void *ls, uint64_t ea, uint32_t n, uint32_t tag)
{
	for (; n; ) {
		const uint32_t k = n < DMA_MAX ? n : DMA_MAX;

		mfc_get(ls, ea, k, tag, 0, 0);
		ls = (uint8_t *)ls + k, ea += k, n -= k;
	}
}

/* byte order 0..15, for unaligned loads: add the misalignment to every byte */
static const vec_uchar16 seq16 = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 };

static always_inline vec_uchar16 align_pat(int off)
{
	return (vec_uchar16)spu_add((vec_ushort8)seq16, spu_splats((unsigned short)((off & 15) * 0x101)));
}

#ifdef IMG_STENCIL
#define AHEAD	4	/* rows fetched in front of the one needed */
#define NOUT	3

/* pointers that sit in the preferred slot */
struct rowp {
	const uint8_t *p;
} __attribute__((aligned(16)));

typedef void (*row_fn)(uint8_t *dst, const struct rowp *rows, unsigned int n);

/* replicate the first and the last pixel of the image over the margin */
static void borders(uint8_t *px0, uint32_t x0, uint32_t n, uint32_t w, uint32_t margin, uint32_t step)
{
	const uint32_t end = n + margin;
	uint32_t i;

	if (!x0)
		for (i = 0; i < margin; i++)
			px0[-(int)margin + (int)i] = px0[i & (step - 1)];
	if (x0 + end > w)
		for (i = w - x0; i < end; i++)
			px0[i] = px0[(int)(i - step)];
}

/* The job's rows in strips of whatever width the local store allows; fn gets 2 ry + 1 row pointers,
 * valid margin bytes to both sides. extra: work bytes per row byte, behind the returned *work. */
static uint32_t stencil_run(const struct img_job *j, uint8_t *mem, uint32_t avail, uint32_t margin,
			    uint32_t ry, uint32_t extra, uint8_t **work, uint32_t *work_row, row_fn fn)
{
	const uint32_t M = RUP(margin, 128u), NR = 2 * ry + 1 + AHEAD, wp = RUP(j->w, 128u);
	const uint32_t fixed = (NR + extra) * 2 * M + RUP((2 * ry + 1) * sizeof(struct rowp), 128u);
	const uint64_t src = EA(j->src), dst = EA(j->dst);
	struct rowp *const rows = (struct rowp *)mem;
	uint8_t *ring, *out[NOUT];
	uint32_t S, RB, x0, i, o = 0;

	mem += RUP((2 * ry + 1) * sizeof(struct rowp), 128u);
	if (avail < fixed + (NR + NOUT + extra) * 128 || 2 * M + 128 > DMA_MAX)
		return IMG_ERR_LS;
	S = (avail - fixed) / (NR + NOUT + extra) & ~127u;
	if (S + 2 * M > DMA_MAX)
		S = DMA_MAX - 2 * M;
	if (S > wp)
		S = wp;
	RB = S + 2 * M;
	ring = mem, mem += NR * RB;
	for (i = 0; i < NOUT; i++, mem += S)
		out[i] = mem;
	if (work)
		*work = mem, *work_row = RB;

	for (x0 = 0; x0 < wp; x0 += S) {
		const uint32_t n = wp - x0 < S ? wp - x0 : S, ml = x0 < M ? x0 : M;
		const uint32_t mr = wp - x0 - n < M ? wp - x0 - n : M;
		const uint32_t last = j->y1 - 1 + ry < j->h - 1 ? j->y1 - 1 + ry : j->h - 1;
		uint32_t fetched = j->y0 > ry ? j->y0 - ry : 0, ready = fetched, y;

		for (y = j->y0; y < j->y1; y++) {
			const uint32_t need = y + ry < last ? y + ry : last;

			for (; fetched <= last && fetched <= need + AHEAD; fetched++)
				mfc_get(ring + fetched % NR * RB + M - ml,
					src + fetched * j->src_stride + x0 - ml, ml + n + mr,
					fetched % NR & 15, 0, 0);
			for (; ready <= need; ready++) {
				tag_wait(1 << (ready % NR & 15));
				borders(ring + ready % NR * RB + M, x0, n, j->w, margin, j->step);
			}
			for (i = 0; i <= 2 * ry; i++) {
				const int32_t r = (int32_t)(y + i - ry);
				const uint32_t c = r < 0 ? 0 : r < (int32_t)j->h ? (uint32_t)r : j->h - 1;

				rows[i].p = ring + c % NR * RB + M;
			}
			tag_wait(1 << (16 + o));
			fn(out[o], rows, n);
			mfc_put(out[o], dst + (y - j->y0) * j->dst_stride + x0, n, 16 + o, 0, 0);
			o = o + 1 < NOUT ? o + 1 : 0;
		}
	}
	tag_wait(((1u << NOUT) - 1) << 16);
	return IMG_OK;
}
#endif

static uint32_t run_job(const struct img_job *j);

int main(uint64_t speid, uint64_t argp, uint64_t envp)
{
	static struct img_job job __attribute__((aligned(128)));
	static struct img_stat st __attribute__((aligned(128)));

	(void)speid, (void)argp, (void)envp;
	spu_write_decrementer(0xffffffff);
	for (;;) {
		const uint32_t hi = spu_read_in_mbox(), lo = spu_read_in_mbox();
		uint32_t t;

		if (!(hi | lo))
			return 0;
		t = spu_read_decrementer();
		dma_wait = 0;
		mfc_get(&job, (uint64_t)hi << 32 | lo, RUP(sizeof(job), 128u), TAG_MISC, 0, 0);
		tag_wait(1u << TAG_MISC);
		st.status = run_job(&job);
		st.seq = job.seq;
		st.dma_wait = dma_wait;
		st.ticks = t - spu_read_decrementer();
		mfc_putf(&st, EA(job.stat), sizeof(st), TAG_MISC, 0, 0);
		tag_wait(1u << TAG_MISC);
		spu_write_out_intr_mbox(job.seq);
	}
}

#endif
