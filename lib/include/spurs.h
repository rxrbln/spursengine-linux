/* SPDX-License-Identifier: GPL-2.0 */
/*
 * libspurs: user space access to the Toshiba SpursEngine SP3 runtime.
 *
 * One struct spurs is one open device file and so one runtime session.
 * Functions return 0, a positive SP3 result code (SP3_RC_*, the runtime
 * refused) or a negative errno (the driver or the library failed).
 * All functions may be called from several threads at once; blocking
 * runtime waits (queues, threads) only block the calling thread.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_H
#define SPURS_H

#include <stddef.h>
#include <stdint.h>
#include <linux/spurs.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SP3 opcodes (docs/runtime.md) */
enum {
	SP3_SESSION_CONNECT = 0x00, SP3_RESOURCE_RESERVE = 0x05, SP3_VERSION = 0x07,
	SP3_OBJECT_ACQUIRE = 0x08, SP3_OBJECT_RELEASE = 0x09, SP3_OBJECT_DELETE = 0x0b,
	SP3_DATA_TRANSFER_R = 0x0f, SP3_MEMORY_CREATE = 0x10, SP3_MEMORY_MAP = 0x15,
	SP3_MEMORY_UNMAP = 0x16, SP3_SESSION_NAME_SET = 0x18,
	SP3_THREAD_CREATE = 0x20, SP3_THREAD_DELETE = 0x23, SP3_THREAD_RESUME = 0x24,
	SP3_THREAD_WAIT = 0x25, SP3_SERVICE_CREATE = 0x38, SP3_SERVICE_DELETE = 0x39,
	SP3_SEMAPHORE_CREATE = 0x40, SP3_SEMAPHORE_WAIT = 0x42, SP3_SEMAPHORE_SIGNAL = 0x43,
	SP3_MQUEUE_CREATE = 0x44, SP3_MQUEUE_WAIT = 0x46, SP3_MQUEUE_SIGNAL = 0x47,
	SP3_WAIT_MULTIPLE = 0x4f, SP3_GET_STATISTICS = 0x6c,
};

/* SP3 result codes */
enum {
	SP3_RC_OK = 0, SP3_RC_INVALID_COMMAND = 2, SP3_RC_INVALID_OBJECT_NAME = 3,
	SP3_RC_INVALID_PARAMETER = 6, SP3_RC_OPERATION_FAILED = 9, SP3_RC_TIMED_OUT = 0x0a,
	SP3_RC_PROTECTION_VIOLATION = 0x0b, SP3_RC_RESOURCE_NOT_AVAILABLE = 0x0d,
	SP3_RC_COMMAND_NOT_IMPLEMENTED = 0x12,
};

/* access attributes: one 4-bit group per agent */
#define SP3_R			8
#define SP3_W			4
#define SP3_X			2
#define SP3_HOST(a)		(a)
#define SP3_SPE(a)		((a) << 8)
#define SP3_SPE_MAPPED(a)	((a) << 12)

/* memory map flags */
#define SP3_MAP_READ		0x10
#define SP3_MAP_WRITE		0x20

/* RESOURCE_RESERVE hw_ip */
#define SP3_RESOURCE_VIP	1	/* H.264 / VC-1 decoder */
#define SP3_RESOURCE_VDEC	2	/* MPEG-2 decoder */
#define SP3_RESOURCE_ENCM	4
#define SP3_RESOURCE_ENCH	8

#define SP3_TIMEOUT_POLL	0
#define SP3_TIMEOUT_INFINITE	0xffffffffu

#define SP3_MSG_MAX		0x350	/* queue message payload */
#define SP3_RESUME_DATA_MAX	0x200

/* transport: the kernel driver, or a simulator (SPURS_SIM=library) */
struct spurs_transport {
	int (*ioctl)(void *ctx, unsigned long req, void *arg);	/* 0 or -errno */
	void (*close)(void *ctx);
};

struct spurs;

/* index: /dev/spursN; returns NULL with errno set */
struct spurs *spurs_open(int index);
struct spurs *spurs_open_path(const char *path);
struct spurs *spurs_open_transport(const struct spurs_transport *t, void *ctx);
void spurs_close(struct spurs *s);

int spurs_info(struct spurs *s, struct spurs_info *info);
int spurs_state(struct spurs *s, struct spurs_state *state);
int spurs_boot(struct spurs *s, unsigned int flags, uint32_t status[2]);
const char *spurs_strerror(int ret);

/* raw command: c->op, c->len, c->data in; reply in c; returns c->status low byte or -errno */
int spurs_cmd(struct spurs *s, struct spurs_cmd *c);

/* sessions and objects */
int spurs_connect(struct spurs *s, uint32_t version[6]);
int spurs_version(struct spurs *s, uint32_t version[6]);
/* SESSION_CONNECT unless this handle has connected already */
int spurs_connect_once(struct spurs *s);
int spurs_reserve(struct spurs *s, uint32_t priority, uint32_t timeout_ms, uint32_t spe_num,
		  uint32_t hw_ip);
int spurs_object_acquire(struct spurs *s, uint32_t name, uint32_t *name2);
int spurs_object_release(struct spurs *s, uint32_t name);
int spurs_object_delete(struct spurs *s, uint32_t name);

/* card memory: size and offsets in multiples of 128 */
int spurs_mem_create(struct spurs *s, uint32_t attr, uint32_t size, unsigned int align_log2,
		     uint32_t *name);
int spurs_mem_map(struct spurs *s, uint32_t name, uint32_t offset, uint32_t size, uint32_t flags,
		  uint32_t *ea);
int spurs_mem_unmap(struct spurs *s, uint32_t ea);
/* any host buffer; unaligned buffers and tails go through a bounce buffer */
int spurs_write(struct spurs *s, uint32_t name, uint32_t offset, const void *buf, size_t size);
int spurs_read(struct spurs *s, uint32_t name, uint32_t offset, void *buf, size_t size);

/* synchronisation objects */
int spurs_queue_create(struct spurs *s, uint32_t attr, uint32_t depth, uint32_t msg_size,
		       uint32_t *name);
int spurs_queue_send(struct spurs *s, uint32_t queue, const void *msg, uint32_t len);
/* *len in: buffer size, out: message length; SP3_RC_TIMED_OUT when empty */
int spurs_queue_recv(struct spurs *s, uint32_t queue, uint32_t timeout_ms, void *msg, uint32_t *len);
int spurs_sem_create(struct spurs *s, uint32_t attr, uint32_t max, uint32_t initial, uint32_t *name);
int spurs_sem_wait(struct spurs *s, uint32_t sem, uint32_t timeout_ms);
int spurs_sem_signal(struct spurs *s, uint32_t sem);
/* waits on up to 32 queues / semaphores; *index the completed one */
int spurs_wait_multiple(struct spurs *s, const uint32_t *objs, unsigned int n, uint32_t timeout_ms,
			unsigned int *index, void *msg, uint32_t *len);

/* SPE threads */
struct spurs_stop {
	uint32_t thread, state, spu_status, npc, reason, data_len;
	uint32_t aux[4];
	uint8_t data[SP3_RESUME_DATA_MAX];
};

enum {
	SP3_STOP_APP_CALL = 2, SP3_STOP_SP3_STOP = 3, SP3_STOP_SP3_EXIT = 4, SP3_STOP_APP_EXIT = 5,
	SP3_STOP_LOADER_ERROR = 7, SP3_STOP_ERROR = 9,
};

int spurs_thread_create(struct spurs *s, uint32_t attr, uint32_t image_ea, uint32_t image_size,
			uint32_t index, uint32_t *thread);
/* data (<= 0x200 bytes): the first 48 bytes are r3..r5 of main; stop may be NULL unless blocking */
int spurs_thread_resume(struct spurs *s, uint32_t thread, int blocking, const void *data,
			uint32_t len, struct spurs_stop *stop);
int spurs_thread_wait(struct spurs *s, uint32_t thread, struct spurs_stop *stop);
int spurs_thread_delete(struct spurs *s, uint32_t thread);

/* system services (codecs) */
int spurs_service_create(struct spurs *s, uint32_t service, const void *param, uint32_t len,
			 uint32_t *handle, void *result, uint32_t *result_len);
int spurs_service_delete(struct spurs *s, uint32_t handle);

/* an SPU ELF image in card memory, mapped for the SPEs */
struct spurs_program {
	uint32_t mem, ea, size;
};

int spurs_program_load(struct spurs *s, const void *elf, size_t size, struct spurs_program *p);
int spurs_program_load_file(struct spurs *s, const char *path, struct spurs_program *p);
void spurs_program_unload(struct spurs *s, struct spurs_program *p);
/* create a thread of the program and start it with argument words (r3..r5, <= 32 words) */
int spurs_program_run(struct spurs *s, const struct spurs_program *p, const uint32_t *args,
		      unsigned int nargs, uint32_t *thread);

/* big-endian helpers */
static inline uint32_t spurs_be32(const void *p)
{
	const uint8_t *b = (const uint8_t *)p;

	return (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
}

static inline void spurs_put_be32(void *p, uint32_t v)
{
	uint8_t *b = (uint8_t *)p;

	b[0] = v >> 24;
	b[1] = v >> 16;
	b[2] = v >> 8;
	b[3] = v;
}

#ifdef __cplusplus
}
#endif

#endif
