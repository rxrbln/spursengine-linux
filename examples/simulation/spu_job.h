/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SPU side helpers of the simulation and audio examples: the job loop
 * (job address by mailbox, completion by mailbox), DMA and a barrier in
 * main memory. Only DMA and mailboxes, so it also runs under libspe2.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPU_JOB_H
#define SPU_JOB_H

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

typedef unsigned int u32;
typedef unsigned long long u64;

#define ALIGNED		__attribute__((aligned(128)))
#define TAG_SYNC	31
#define S(x)		spu_splats((float)(x))

static inline void dma_wait(u32 mask)
{
	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
}

static inline u64 job_wait(void)
{
	const u64 hi = spu_read_in_mbox();

	return hi << 32 | spu_read_in_mbox();
}

/* one 128-byte line per SPE at ea, word 0 counts the barriers of this job */
struct barrier {
	u64 ea;
	u32 self, count, passed;
};

static u32 sync_line[32] ALIGNED;
static u32 sync_own[32] ALIGNED;

/* the data before it must be complete or in tag group TAG_SYNC */
static __attribute__((unused)) void barrier(struct barrier *b)
{
	u32 i;

	sync_own[0] = ++b->passed;
	mfc_putf(sync_own, b->ea + b->self * 128, 128, TAG_SYNC, 0, 0);
	dma_wait(1u << TAG_SYNC);
	for (i = 0; i < b->count;) {
		mfc_get(sync_line, b->ea + i * 128, 128, TAG_SYNC, 0, 0);
		dma_wait(1u << TAG_SYNC);
		if (*(volatile u32 *)sync_line >= b->passed)
			i++;
	}
}

/* GCC may call these for structure copies */
void *memset(void *d, int c, __SIZE_TYPE__ n)
{
	char *p = d;

	while (n--)
		*p++ = c;
	return d;
}

void *memcpy(void *d, const void *s, __SIZE_TYPE__ n)
{
	char *p = d;
	const char *q = s;

	while (n--)
		*p++ = *q++;
	return d;
}

#endif
