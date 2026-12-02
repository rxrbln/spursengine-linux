// SPDX-License-Identifier: GPL-2.0
/*
 * libspurs: SP3 runtime commands over /dev/spursN.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <dlfcn.h>
#include <pthread.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "spurs.h"

#define XFER_ALIGN	128u

struct spurs {
	const struct spurs_transport *t;
	void *ctx;
	uint32_t max_transfer;
	pthread_mutex_t lock;
	int connected;
};

static int dev_ioctl(void *ctx, unsigned long req, void *arg)
{
	int fd = (int)(intptr_t)ctx, ret = ioctl(fd, req, arg) ? -errno : 0;
	struct spurs_cmd *c = req == SPURS_IOC_XFER ? &((struct spurs_xfer *)arg)->cmd : arg;

	/* a signal does not take the request back from the card: wait on for its reply */
	while (ret == -EINTR && (req == SPURS_IOC_CMD || req == SPURS_IOC_XFER)) {
		ret = ioctl(fd, SPURS_IOC_RESUME, c) ? -errno : 0;
		if (ret == -ENOTTY)
			return -EINTR;
	}
	return ret;
}

static void dev_close(void *ctx)
{
	close((int)(intptr_t)ctx);
}

static const struct spurs_transport dev_transport = { dev_ioctl, dev_close };

struct spurs *spurs_open_transport(const struct spurs_transport *t, void *ctx)
{
	struct spurs *s = calloc(1, sizeof(*s));

	if (!s)
		return NULL;
	s->t = t;
	s->ctx = ctx;
	pthread_mutex_init(&s->lock, NULL);
	return s;
}

struct spurs *spurs_open_path(const char *path)
{
	struct spurs *s;
	int fd = open(path, O_RDWR | O_CLOEXEC);

	if (fd < 0)
		return NULL;
	s = spurs_open_transport(&dev_transport, (void *)(intptr_t)fd);
	if (!s)
		close(fd);
	return s;
}

/* SPURS_SIM names a simulator library with spurs_sim_open() */
static struct spurs *sim_open(const char *lib, int index)
{
	int (*open_fn)(int, const struct spurs_transport **, void **);
	const struct spurs_transport *t;
	void *h = dlopen(lib, RTLD_NOW | RTLD_LOCAL), *ctx;

	if (!h) {
		fprintf(stderr, "libspurs: %s\n", dlerror());
		errno = ENOENT;
		return NULL;
	}
	open_fn = (int (*)(int, const struct spurs_transport **, void **))dlsym(h, "spurs_sim_open");
	if (!open_fn) {
		errno = ENOSYS;
		return NULL;
	}
	if (open_fn(index, &t, &ctx) < 0)
		return NULL;
	return spurs_open_transport(t, ctx);
}

struct spurs *spurs_open(int index)
{
	const char *sim = getenv("SPURS_SIM");
	char path[32];

	if (sim && *sim)
		return sim_open(sim, index);
	snprintf(path, sizeof(path), "/dev/spurs%d", index);
	return spurs_open_path(path);
}

void spurs_close(struct spurs *s)
{
	if (!s)
		return;
	if (s->t->close)
		s->t->close(s->ctx);
	pthread_mutex_destroy(&s->lock);
	free(s);
}

int spurs_info(struct spurs *s, struct spurs_info *info)
{
	int ret = s->t->ioctl(s->ctx, SPURS_IOC_INFO, info);

	if (!ret && info->max_transfer)
		s->max_transfer = info->max_transfer;
	return ret;
}

int spurs_state(struct spurs *s, struct spurs_state *state)
{
	return s->t->ioctl(s->ctx, SPURS_IOC_STATE, state);
}

int spurs_boot(struct spurs *s, unsigned int flags, uint32_t status[2])
{
	struct spurs_boot b = { .flags = flags };
	int ret = s->t->ioctl(s->ctx, SPURS_IOC_BOOT, &b);

	if (status) {
		status[0] = b.status[0];
		status[1] = b.status[1];
	}
	return ret;
}

const char *spurs_strerror(int ret)
{
	static const char *const rc[] = {
		"ok", "authentication failed", "invalid command", "invalid object name",
		"invalid object", "invalid operation", "invalid parameter", "invalid session",
		"object deleted", "operation failed", "timed out", "protection violation",
		"resource limit reached", "resource not available", "segmentation violation",
		"transient error", "session deleted", "packet broken", "command not implemented",
		"invalid service", "session reservation lost",
	};

	if (ret < 0)
		return strerror(-ret);
	if ((unsigned int)ret < sizeof(rc) / sizeof(rc[0]))
		return rc[ret];
	return "SP3 error";
}

int spurs_cmd(struct spurs *s, struct spurs_cmd *c)
{
	int ret = s->t->ioctl(s->ctx, SPURS_IOC_CMD, c);

	return ret ? ret : c->status & 0xff;
}

static void cmd_init(struct spurs_cmd *c, uint16_t op, uint16_t len)
{
	memset(c, 0, offsetof(struct spurs_cmd, data) + len);
	c->op = op;
	c->len = len;
}

static void put_words(struct spurs_cmd *c, const uint32_t *w, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		spurs_put_be32(c->data + 4 * i, w[i]);
}

/* command with payload words and one reply word */
static int cmd_words(struct spurs *s, uint16_t op, const uint32_t *w, unsigned int n, uint16_t len,
		     uint32_t *out)
{
	struct spurs_cmd c;
	int ret;

	cmd_init(&c, op, len);
	put_words(&c, w, n);
	ret = spurs_cmd(s, &c);
	if (!ret && out)
		*out = spurs_be32(c.data);
	return ret;
}

static int cmd_version_words(struct spurs *s, uint16_t op, uint32_t version[6])
{
	const uint32_t z = 0;
	struct spurs_cmd c;
	int ret, i;

	cmd_init(&c, op, 4);
	put_words(&c, &z, 1);
	ret = spurs_cmd(s, &c);
	if (!ret && version)
		for (i = 0; i < 6; i++)
			version[i] = spurs_be32(c.data + 4 * i);
	return ret;
}

int spurs_connect(struct spurs *s, uint32_t version[6])
{
	return cmd_version_words(s, SP3_SESSION_CONNECT, version);
}

int spurs_version(struct spurs *s, uint32_t version[6])
{
	return cmd_version_words(s, SP3_VERSION, version);
}

int spurs_connect_once(struct spurs *s)
{
	struct spurs_state st;
	int ret = 0;

	pthread_mutex_lock(&s->lock);
	/* like Toshiba's library: boot a halted card (after loading, resume or idle power-down) */
	if (!s->connected && !spurs_state(s, &st) && st.fw_state != SPURS_FW_RUNNING)
		ret = spurs_boot(s, 0, NULL);
	if (!s->connected && !ret)
		ret = spurs_connect(s, NULL);
	if (!ret)
		s->connected = 1;
	pthread_mutex_unlock(&s->lock);
	return ret;
}

int spurs_reserve(struct spurs *s, uint32_t priority, uint32_t timeout_ms, uint32_t spe_num,
		  uint32_t hw_ip)
{
	const uint32_t w[4] = { priority, timeout_ms, spe_num, hw_ip };

	return cmd_words(s, SP3_RESOURCE_RESERVE, w, 4, 0x10, NULL);
}

int spurs_object_acquire(struct spurs *s, uint32_t name, uint32_t *name2)
{
	return cmd_words(s, SP3_OBJECT_ACQUIRE, &name, 1, 4, name2);
}

int spurs_object_release(struct spurs *s, uint32_t name)
{
	return cmd_words(s, SP3_OBJECT_RELEASE, &name, 1, 4, NULL);
}

int spurs_object_delete(struct spurs *s, uint32_t name)
{
	return cmd_words(s, SP3_OBJECT_DELETE, &name, 1, 4, NULL);
}

int spurs_mem_create(struct spurs *s, uint32_t attr, uint32_t size, unsigned int align_log2,
		     uint32_t *name)
{
	const uint32_t w[5] = { attr, align_log2 ? 2 : 0, 0, size, align_log2 };

	return cmd_words(s, SP3_MEMORY_CREATE, w, 5, 0x14, name);
}

int spurs_mem_map(struct spurs *s, uint32_t name, uint32_t offset, uint32_t size, uint32_t flags,
		  uint32_t *ea)
{
	const uint32_t w[6] = { name, offset, size, 0, 0, flags };

	return cmd_words(s, SP3_MEMORY_MAP, w, 6, 0x18, ea);
}

int spurs_mem_unmap(struct spurs *s, uint32_t ea)
{
	const uint32_t w[2] = { ea, 0 };

	return cmd_words(s, SP3_MEMORY_UNMAP, w, 2, 8, NULL);
}

static uint32_t max_transfer(struct spurs *s)
{
	struct spurs_info info;

	if (!s->max_transfer && !spurs_info(s, &info) && !info.max_transfer)
		return 0;
	return s->max_transfer & ~(XFER_ALIGN - 1);
}

/* one transfer of whole 128-byte blocks from / to an aligned buffer */
static int xfer_one(struct spurs *s, uint32_t name, uint32_t offset, void *buf, uint32_t size,
		    int to_card)
{
	const uint32_t w[9] = { to_card ? 1 : 2, name, offset, 0, 0, 0, size, 0, 0 };
	struct spurs_xfer x;
	int ret;

	memset(&x, 0, sizeof(x));
	x.addr = (uintptr_t)buf;
	x.size = size;
	x.dir = to_card ? SPURS_XFER_TO_CARD : SPURS_XFER_FROM_CARD;
	cmd_init(&x.cmd, SP3_DATA_TRANSFER_R, 0x24);
	put_words(&x.cmd, w, 9);
	ret = s->t->ioctl(s->ctx, SPURS_IOC_XFER, &x);
	return ret ? ret : x.cmd.status & 0xff;
}

/* writes whole 128-byte blocks: the tail of a partial last block is zero */
static int xfer(struct spurs *s, uint32_t name, uint32_t offset, void *buf, size_t size, int to_card)
{
	uint32_t chunk = max_transfer(s);
	uint8_t *p = buf, *bounce = NULL;
	int ret = 0;

	if (!chunk)
		return -ENODEV;
	if (offset & (XFER_ALIGN - 1))
		return -EINVAL;
	while (size && !ret) {
		size_t n = size < chunk ? size : chunk;
		uint32_t blocks = (n + XFER_ALIGN - 1) & ~(XFER_ALIGN - 1);

		if (((uintptr_t)p & (XFER_ALIGN - 1)) || blocks != n) {
			if (!bounce && posix_memalign((void **)&bounce, 4096, chunk))
				return -ENOMEM;
			if (to_card) {
				memcpy(bounce, p, n);
				memset(bounce + n, 0, blocks - n);
			}
			ret = xfer_one(s, name, offset, bounce, blocks, to_card);
			if (!ret && !to_card)
				memcpy(p, bounce, n);
		} else {
			ret = xfer_one(s, name, offset, p, blocks, to_card);
		}
		p += n;
		offset += blocks;
		size -= n;
	}
	free(bounce);
	return ret;
}

int spurs_write(struct spurs *s, uint32_t name, uint32_t offset, const void *buf, size_t size)
{
	return xfer(s, name, offset, (void *)buf, size, 1);
}

int spurs_read(struct spurs *s, uint32_t name, uint32_t offset, void *buf, size_t size)
{
	return xfer(s, name, offset, buf, size, 0);
}

int spurs_queue_create(struct spurs *s, uint32_t attr, uint32_t depth, uint32_t msg_size,
		       uint32_t *name)
{
	const uint32_t w[3] = { attr, depth, msg_size };

	return cmd_words(s, SP3_MQUEUE_CREATE, w, 3, 0xc, name);
}

int spurs_queue_send(struct spurs *s, uint32_t queue, const void *msg, uint32_t len)
{
	const uint32_t w[4] = { queue, 0, 0, len };
	struct spurs_cmd c;

	if (len > SP3_MSG_MAX)
		return -EINVAL;
	cmd_init(&c, SP3_MQUEUE_SIGNAL, 0x10 + len);
	put_words(&c, w, 4);
	memcpy(c.data + 0x10, msg, len);
	return spurs_cmd(s, &c);
}

static int msg_out(const struct spurs_cmd *c, void *msg, uint32_t *len)
{
	uint32_t n = spurs_be32(c->data + 0xc);

	if (n > SP3_MSG_MAX || n > *len)
		return -EMSGSIZE;
	memcpy(msg, c->data + 0x10, n);
	*len = n;
	return 0;
}

int spurs_queue_recv(struct spurs *s, uint32_t queue, uint32_t timeout_ms, void *msg, uint32_t *len)
{
	const uint32_t w[4] = { queue, 0, 0, timeout_ms };
	struct spurs_cmd c;
	int ret;

	cmd_init(&c, SP3_MQUEUE_WAIT, 0x10);
	put_words(&c, w, 4);
	ret = spurs_cmd(s, &c);
	return ret ? ret : msg_out(&c, msg, len);
}

int spurs_sem_create(struct spurs *s, uint32_t attr, uint32_t max, uint32_t initial, uint32_t *name)
{
	const uint32_t w[3] = { attr, max, initial };

	return cmd_words(s, SP3_SEMAPHORE_CREATE, w, 3, 0xc, name);
}

int spurs_sem_wait(struct spurs *s, uint32_t sem, uint32_t timeout_ms)
{
	const uint32_t w[4] = { sem, 0, 0, timeout_ms };

	return cmd_words(s, SP3_SEMAPHORE_WAIT, w, 4, 0x10, NULL);
}

int spurs_sem_signal(struct spurs *s, uint32_t sem)
{
	const uint32_t w[4] = { sem, 0, 0, 0 };

	return cmd_words(s, SP3_SEMAPHORE_SIGNAL, w, 4, 0x10, NULL);
}

int spurs_wait_multiple(struct spurs *s, const uint32_t *objs, unsigned int n, uint32_t timeout_ms,
			unsigned int *index, void *msg, uint32_t *len)
{
	struct spurs_cmd c;
	unsigned int i;
	int ret;

	if (!n || n > 32)
		return -EINVAL;
	cmd_init(&c, SP3_WAIT_MULTIPLE, 0x10 * (n + 1));
	spurs_put_be32(c.data, n);
	spurs_put_be32(c.data + 4, timeout_ms);
	for (i = 0; i < n; i++)
		spurs_put_be32(c.data + 0x10 * (i + 1), objs[i]);
	ret = spurs_cmd(s, &c);
	if (ret)
		return ret;
	*index = spurs_be32(c.data);
	ret = spurs_be32(c.data + 4) & 0xff;
	if (!ret && msg)
		return msg_out(&c, msg, len);
	return ret;
}

int spurs_thread_create(struct spurs *s, uint32_t attr, uint32_t image_ea, uint32_t image_size,
			uint32_t index, uint32_t *thread)
{
	struct spurs_cmd c;
	int ret;

	cmd_init(&c, SP3_THREAD_CREATE, 0xa0);
	spurs_put_be32(c.data, attr);
	spurs_put_be32(c.data + 0x1c, 12);		/* loader data: {EA, size, program index} */
	spurs_put_be32(c.data + 0x20, image_ea);
	spurs_put_be32(c.data + 0x24, image_size);
	spurs_put_be32(c.data + 0x28, index);
	ret = spurs_cmd(s, &c);
	if (!ret)
		*thread = spurs_be32(c.data);
	return ret;
}

static void stop_out(const struct spurs_cmd *c, struct spurs_stop *st)
{
	unsigned int i;

	if (!st)
		return;
	st->thread = spurs_be32(c->data);
	st->state = spurs_be32(c->data + 0x04);
	st->spu_status = spurs_be32(c->data + 0x10);
	st->npc = spurs_be32(c->data + 0x14);
	st->reason = spurs_be32(c->data + 0x18);
	st->data_len = spurs_be32(c->data + 0x1c);
	if (st->data_len > SP3_RESUME_DATA_MAX)
		st->data_len = SP3_RESUME_DATA_MAX;
	for (i = 0; i < 4; i++)
		st->aux[i] = spurs_be32(c->data + 0x20 + 4 * i);
	memcpy(st->data, c->data + 0x30, st->data_len);
}

int spurs_thread_resume(struct spurs *s, uint32_t thread, int blocking, const void *data,
			uint32_t len, struct spurs_stop *stop)
{
	struct spurs_cmd c;
	int ret;

	if (len > SP3_RESUME_DATA_MAX)
		return -EINVAL;
	cmd_init(&c, SP3_THREAD_RESUME, 0x20 + len);
	spurs_put_be32(c.data, thread);
	spurs_put_be32(c.data + 4, blocking ? 1 : 0);
	spurs_put_be32(c.data + 8, 0xffffffff);
	spurs_put_be32(c.data + 0x1c, len);
	if (len)
		memcpy(c.data + 0x20, data, len);
	ret = spurs_cmd(s, &c);
	if (!ret && blocking)
		stop_out(&c, stop);
	return ret;
}

int spurs_thread_wait(struct spurs *s, uint32_t thread, struct spurs_stop *stop)
{
	struct spurs_cmd c;
	int ret;

	cmd_init(&c, SP3_THREAD_WAIT, 4);
	spurs_put_be32(c.data, thread);
	ret = spurs_cmd(s, &c);
	if (!ret)
		stop_out(&c, stop);
	return ret;
}

int spurs_thread_delete(struct spurs *s, uint32_t thread)
{
	return cmd_words(s, SP3_THREAD_DELETE, &thread, 1, 4, NULL);
}

int spurs_service_create(struct spurs *s, uint32_t service, const void *param, uint32_t len,
			 uint32_t *handle, void *result, uint32_t *result_len)
{
	struct spurs_cmd c;
	uint32_t n;
	int ret;

	if (len > SPURS_CMD_DATA_SIZE - 0x10)
		return -EINVAL;
	cmd_init(&c, SP3_SERVICE_CREATE, 0x10 + len);
	spurs_put_be32(c.data, service);
	spurs_put_be32(c.data + 4, len);
	memcpy(c.data + 0x10, param, len);
	ret = spurs_cmd(s, &c);
	if (ret)
		return ret;
	*handle = spurs_be32(c.data);
	if (result) {
		n = spurs_be32(c.data + 4);
		if (n > SPURS_CMD_DATA_SIZE - 0x10 || n > *result_len)
			return -EMSGSIZE;
		memcpy(result, c.data + 0x10, n);
		*result_len = n;
	}
	return 0;
}

int spurs_service_delete(struct spurs *s, uint32_t handle)
{
	return cmd_words(s, SP3_SERVICE_DELETE, &handle, 1, 4, NULL);
}

int spurs_program_load(struct spurs *s, const void *elf, size_t size, struct spurs_program *p)
{
	const uint8_t *e = elf;
	uint32_t asize = (size + XFER_ALIGN - 1) & ~(XFER_ALIGN - 1);
	int ret;

	/* 32-bit big-endian ELF for the SPU (machine 23) */
	if (size < 52 || memcmp(e, "\177ELF", 4) || e[4] != 1 || e[5] != 2 || e[18] != 0 || e[19] != 23)
		return -ENOEXEC;
	memset(p, 0, sizeof(*p));
	ret = spurs_mem_create(s, SP3_HOST(SP3_W | SP3_X) | SP3_SPE_MAPPED(SP3_R), asize, 0, &p->mem);
	if (ret)
		return ret;
	p->size = asize;
	ret = spurs_mem_map(s, p->mem, 0, asize, SP3_MAP_READ, &p->ea);
	if (!ret)
		ret = spurs_write(s, p->mem, 0, elf, size);
	if (ret)
		spurs_program_unload(s, p);
	return ret;
}

int spurs_program_load_file(struct spurs *s, const char *path, struct spurs_program *p)
{
	struct stat sb;
	void *buf;
	int fd, ret;

	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return -errno;
	if (fstat(fd, &sb) || sb.st_size <= 0 || sb.st_size > (1 << 26)) {
		close(fd);
		return -EINVAL;
	}
	buf = malloc(sb.st_size);
	if (!buf) {
		close(fd);
		return -ENOMEM;
	}
	ret = read(fd, buf, sb.st_size) == sb.st_size ? spurs_program_load(s, buf, sb.st_size, p) : -EIO;
	close(fd);
	free(buf);
	return ret;
}

void spurs_program_unload(struct spurs *s, struct spurs_program *p)
{
	if (p->ea)
		spurs_mem_unmap(s, p->ea);
	if (p->mem)
		spurs_object_delete(s, p->mem);
	memset(p, 0, sizeof(*p));
}

int spurs_program_run(struct spurs *s, const struct spurs_program *p, const uint32_t *args,
		      unsigned int nargs, uint32_t *thread)
{
	uint8_t data[0x80] = { 0 };
	unsigned int i;
	int ret;

	if (nargs > sizeof(data) / 4)
		return -EINVAL;
	for (i = 0; i < nargs; i++)
		spurs_put_be32(data + 4 * i, args[i]);
	ret = spurs_thread_create(s, SP3_HOST(SP3_R | SP3_W | SP3_X), p->ea, p->size, 0, thread);
	if (ret)
		return ret;
	ret = spurs_thread_resume(s, *thread, 0, data, sizeof(data), NULL);
	if (ret)
		spurs_thread_delete(s, *thread);
	return ret;
}
