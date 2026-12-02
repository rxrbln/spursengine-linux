/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Crypto jobs for one SPE: the 64 bit EA of a struct crypto_job comes through
 * the inbound mailbox (0 ends the program), the result block is written after
 * all data, then the job's number goes to the interrupting mailbox.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu_crypto.h"

#define BUF 16384
#define TAG 0

static struct crypto_job job __attribute__((aligned(128)));
static struct crypto_result res __attribute__((aligned(128)));
static vu8 buf[2][BUF / 16] __attribute__((aligned(128)));
static uint32_t waited;

void dma_wait(unsigned int mask)
{
	const uint32_t t = spu_read_decrementer();

	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
	waited += t - spu_read_decrementer();
}

/* the bytes of the last quadword behind the message become 0, not key stream */
static void clear_tail(vu8 *p, unsigned int n)
{
	if (n & 15)
		p[n / 16] = spu_and(p[n / 16], spu_slqwbyte(spu_splats((unsigned char)0xff), 16 - (n & 15)));
}

static void cipher_job(uint64_t ea, uint64_t bytes)
{
	uint64_t get = ea, put = ea;
	unsigned int len[2] = { 0, 0 }, b, n;
	vu8 rk[11];

	if (job.op == JOB_AES128_CTR)
		aes128_expand((const vu8 *)job.key, rk);
	for (b = 0; b < 2; b++) {
		len[b] = n = bytes < BUF ? bytes : BUF;
		if (n)
			mfc_get(buf[b], get, (n + 15) & ~15u, TAG + b, 0, 0);
		get += n;
		bytes -= n;
	}
	for (b = 0; len[b]; b ^= 1) {
		dma_wait(1 << (TAG + b));
		if (job.op == JOB_AES128_CTR)
			aes128_ctr_xor(buf[b], len[b], rk, (vu32 *)job.iv);
		else
			chacha20_xor(buf[b], len[b], (const uint32_t *)job.key, (uint32_t *)job.iv);
		clear_tail(buf[b], len[b]);
		mfc_put(buf[b], put, (len[b] + 15) & ~15u, TAG + b, 0, 0);
		put += len[b];
		len[b] = n = bytes < BUF ? bytes : BUF;
		/* fenced: the buffer is written out before it is filled again */
		if (n)
			mfc_getf(buf[b], get, (n + 15) & ~15u, TAG + b, 0, 0);
		get += n;
		bytes -= n;
	}
	dma_wait(3 << TAG);
}

int main(uint64_t speid, uint64_t argp, uint64_t envp)
{
	(void)speid;
	(void)argp;
	(void)envp;
	aes_init();
	spu_write_decrementer(0xffffffff);
	for (;;) {
		const uint32_t hi = spu_read_in_mbox();
		const uint64_t ea = (uint64_t)hi << 32 | spu_read_in_mbox();
		uint32_t t0;

		if (!ea)
			return 0;
		t0 = spu_read_decrementer();
		waited = 0;
		mfc_get(&job, ea, sizeof(job), TAG, 0, 0);
		dma_wait(1 << TAG);
		switch (job.op) {
		case JOB_CHACHA20:
		case JOB_AES128_CTR:
			cipher_job(job.ea, job.count);
			break;
		case JOB_SHA256:
			sha256_job(job.ea, job.count);
			break;
		case JOB_PBKDF2:
			pbkdf2_job(job.ea, job.count, job.iterations);
			break;
		}
		res.ticks = t0 - spu_read_decrementer();
		res.wait = waited;
		res.seq = job.seq;
		mfc_putb(&res, job.result_ea, sizeof(res), TAG, 0, 0);
		dma_wait(1 << TAG);
		spu_write_out_intr_mbox(job.seq);
	}
}
