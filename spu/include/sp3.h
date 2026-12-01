/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SP3 runtime calls from SPU code: a packet in LS and "stop 0x3000"
 * followed by the packet address; the runtime resumes after that word
 * with the reply in the packet (docs/runtime.md, SPU program ABI).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SP3_H
#define SP3_H

#include <stdint.h>

#define SP3_PAYLOAD		0x380

struct sp3_packet {
	uint32_t len;		/* payload length */
	uint32_t op;		/* op in, SP3 result out */
	uint32_t cap;
	uint32_t pad;
	uint32_t w[SP3_PAYLOAD / 4];
} __attribute__((aligned(128)));

extern struct sp3_packet sp3_pkt;

/* returns the SP3 result; the reply is in sp3_pkt.w */
static inline uint32_t sp3_call(uint32_t op, uint32_t len)
{
	sp3_pkt.len = len;
	sp3_pkt.op = op;
	sp3_pkt.cap = SP3_PAYLOAD;
	__asm__ volatile("sync\n\tstop 0x3000\n\t.long sp3_pkt" ::: "memory");
	return sp3_pkt.op;
}

enum {
	SP3_OP_OBJECT_DELETE = 0x0b, SP3_OP_MEMORY_MAP = 0x15, SP3_OP_MEMORY_UNMAP = 0x16,
	SP3_OP_SERVICE_CREATE = 0x38, SP3_OP_SERVICE_DELETE = 0x39,
	SP3_OP_MQUEUE_WAIT = 0x46, SP3_OP_MQUEUE_SIGNAL = 0x47, SP3_OP_WAIT_MULTIPLE = 0x4f,
};

#define SP3_RC_TIMED_OUT		0x0a
#define SP3_RC_INVALID_COMMAND		0x02
#define SP3_RC_COMMAND_NOT_IMPLEMENTED	0x12
#define SP3_TIMEOUT_INFINITE		0xffffffffu

#endif
