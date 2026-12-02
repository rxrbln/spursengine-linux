// SPDX-License-Identifier: GPL-2.0
/*
 * Lock line checks: argp = the test line, envp = mode << 32 | count.
 * Mode 0: count atomic increments of word 0, then of word 2 (done).
 * Mode 1: take jobs from dav1d's SPE ring (spe_ring.h, blocking on the
 * reservation lost event), report each on the interrupting mailbox.
 * Mode 2: report every change of word 1 seen by polling with getllar,
 * mode 3: with plain gets; 0 ends.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include "spe_ring.h"

static unsigned int l[32] __attribute__((aligned(128)));

static void inc(unsigned long long ea, int w)
{
	do {
		mfc_getllar(l, ea, 0, 0);
		mfc_read_atomic_status();
		l[w]++;
		mfc_putllc(l, ea, 0, 0);
	} while (mfc_read_atomic_status() & MFC_PUTLLC_STATUS);
}

int main(unsigned long long spe, unsigned long long argp, unsigned long long envp)
{
	unsigned int n = envp;

	(void)spe;
	if (envp >> 33) {
		unsigned int last = 0;

		for (;;) {
			if (envp >> 32 == 2) {
				mfc_getllar(l, argp, 0, 0);
				mfc_read_atomic_status();
			} else {
				mfc_get(l, argp, 128, 0, 0, 0);
				mfc_write_tag_mask(1);
				mfc_read_tag_status_all();
			}
			if (l[1] == 0xffffffff)
				return 0;
			if (l[1] != last)
				spu_write_out_intr_mbox(last = l[1]);
		}
	}
	if (envp >> 32) {
		unsigned long long ea;

		spe_ring_init();
		while ((ea = spe_ring_next(argp)))
			spu_write_out_intr_mbox(ea);
		return 0;
	}
	while (n--)
		inc(argp, 0);
	inc(argp, 2);
	return 0;
}
