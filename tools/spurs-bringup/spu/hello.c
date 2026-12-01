// SPDX-License-Identifier: GPL-2.0
/*
 * First SpursEngine SPU program: write a greeting and a few values into
 * the host's result buffer. The run data arrives in r3: { EA high, EA low,
 * size, 0 }.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <spu_intrinsics.h>
#include <spu_mfcio.h>

static unsigned char buf[128] __attribute__((aligned(128)));

int main(vector unsigned int arg)
{
	static const char msg[] = "hello from the SpursEngine";
	unsigned long long ea = (unsigned long long)spu_extract(arg, 0) << 32 | spu_extract(arg, 1);
	unsigned int *w = (unsigned int *)(buf + 64), i;

	for (i = 0; i < sizeof(msg); i++)
		buf[i] = msg[i];
	w[0] = 0x5350e000;			/* marker */
	w[1] = spu_extract(arg, 2);		/* buffer size from the host */
	w[2] = spu_readch(SPU_RdDec);
	w[3] = (unsigned int)ea;
	mfc_put(buf, ea, sizeof(buf), 0, 0, 0);
	mfc_write_tag_mask(1);
	mfc_read_tag_status_all();
	return 0;
}
