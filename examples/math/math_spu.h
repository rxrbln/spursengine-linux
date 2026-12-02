/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Frame of the SPU programs: job EAs come as two inbound mailbox words
 * (0 ends), the job goes back with its results, then its sequence number
 * on the interrupting outbound mailbox. libspe2 mechanisms only.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef MATH_SPU_H
#define MATH_SPU_H

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include "math_job.h"

#define ALIGNED __attribute__((aligned(128)))
#define JOB_TAG 31

extern char _end[];

static unsigned int wait_ticks;

/* local store from the end of the program up to the stack reserve */
static inline char *ls_heap(void) { return (char *)(((unsigned int)_end + 127) & ~127); }
static inline unsigned int ls_free(void) { return 0x3e000 - (unsigned int)ls_heap(); }

static inline void dma_wait(unsigned int mask)
{
	const unsigned int t = spu_read_decrementer();

	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
	wait_ticks += t - spu_read_decrementer();
}

/* any multiple of 16 bytes in 16 KB pieces */
static inline void dma_get(void *ls, unsigned long long ea, unsigned int n, unsigned int tag)
{
	for (unsigned int o = 0; o < n; o += 16384)
		mfc_get((char *)ls + o, ea + o, n - o < 16384 ? n - o : 16384, tag, 0, 0);
}

static inline void dma_put(const void *ls, unsigned long long ea, unsigned int n, unsigned int tag)
{
	for (unsigned int o = 0; o < n; o += 16384)
		mfc_put((volatile char *)ls + o, ea + o, n - o < 16384 ? n - o : 16384, tag, 0, 0);
}

static void run(struct MATH_JOB *j);

static union {
	struct MATH_JOB j;
	char pad[(sizeof(struct MATH_JOB) + 127) & ~127];
} job ALIGNED;

int main(void)
{
	for (;;) {
		unsigned long long ea = spu_read_in_mbox();
		unsigned int t;

		ea = ea << 32 | spu_read_in_mbox();
		if (!ea)
			return 0;
		spu_write_decrementer(0xffffffff);
		wait_ticks = 0;
		mfc_get(&job, ea, sizeof(job), JOB_TAG, 0, 0);
		dma_wait(1u << JOB_TAG);
		t = spu_read_decrementer();
		wait_ticks = 0;
		run(&job.j);
		dma_wait(0xffffffff);
		job.j.h.ticks = t - spu_read_decrementer();
		job.j.h.wait = wait_ticks;
		mfc_putf(&job, ea, sizeof(job), JOB_TAG, 0, 0);
		dma_wait(1u << JOB_TAG);
		spu_write_out_intr_mbox(job.j.h.seq);
	}
}

#endif
