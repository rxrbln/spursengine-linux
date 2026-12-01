// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine card bring-up: PCI view, firmware boot, runtime version, a
 * first SPU program.
 *   spurs-bringup [-d /dev/spurs0] info | boot [-f] | version | hello [spu.elf]
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <linux/spurs.h>

/* SP3 opcodes and attributes (docs/runtime.md) */
enum {
	SP3_SESSION_CONNECT = 0x00, SP3_VERSION = 0x07, SP3_OBJECT_DELETE = 0x0b,
	SP3_DATA_TRANSFER_R = 0x0f, SP3_MEMORY_CREATE = 0x10, SP3_MEMORY_MAP = 0x15,
	SP3_MEMORY_UNMAP = 0x16, SP3_THREAD_CREATE = 0x20, SP3_THREAD_DELETE = 0x23,
	SP3_THREAD_RESUME = 0x24,
};
#define ATTR_R		8
#define ATTR_W		4
#define ATTR_X		2
#define HOST(a)		(a)
#define SPE_MAPPED(a)	((a) << 12)
#define MAP_READ	0x10
#define MAP_WRITE	0x20
#define RESUME_BLOCKING	1

static const char *dev_path = "/dev/spurs0";
static int fd = -1;

static void die(const char *what)
{
	fprintf(stderr, "%s: %s\n", what, strerror(errno));
	exit(1);
}

static uint32_t rd32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];
}

static void wr32(uint8_t *p, uint32_t v)
{
	p[0] = v >> 24;
	p[1] = v >> 16;
	p[2] = v >> 8;
	p[3] = v;
}

/* SP3 command with payload words; returns the SP3 status, reply in c */
static int sp3(struct spurs_cmd *c, uint16_t op, const uint32_t *w, unsigned int nw, uint16_t len)
{
	unsigned int i;

	memset(c, 0, sizeof(*c));
	c->op = op;
	c->len = len;
	for (i = 0; i < nw; i++)
		wr32(c->data + 4 * i, w[i]);
	if (ioctl(fd, SPURS_IOC_CMD, c))
		die("SPURS_IOC_CMD");
	if (c->status)
		fprintf(stderr, "op %#x: SP3 status %#x, driver status %#x\n", op, c->status, c->spd_status);
	return c->status;
}

static int sp3_word(uint16_t op, const uint32_t *w, unsigned int nw, uint16_t len, uint32_t *out)
{
	struct spurs_cmd c;
	int st = sp3(&c, op, w, nw, len);

	if (!st && out)
		*out = rd32(c.data);
	return st;
}

static void open_dev(void)
{
	fd = open(dev_path, O_RDWR);
	if (fd < 0)
		die(dev_path);
}

/* PCI config space of the card through sysfs */
static void pci_view(void)
{
	char link[PATH_MAX], path[PATH_MAX + 32];
	uint8_t cfg[256] = { 0 };
	unsigned long long start, end, flags;
	unsigned int p, n = 0;
	ssize_t len;
	FILE *f;
	int cf;

	snprintf(link, sizeof(link), "/sys/class/misc/%s/device", strrchr(dev_path, '/') + 1);
	if (!realpath(link, path)) {
		fprintf(stderr, "%s: %s\n", link, strerror(errno));
		return;
	}
	printf("PCI device      %s\n", strrchr(path, '/') + 1);
	strcat(path, "/config");
	cf = open(path, O_RDONLY);
	len = cf < 0 ? -1 : read(cf, cfg, sizeof(cfg));
	if (cf >= 0)
		close(cf);
	if (len < 64) {
		fprintf(stderr, "%s: can not read the configuration space\n", path);
		return;
	}
	if (len < 256)
		printf("(only %zd bytes of configuration space: run as root for the capabilities)\n", len);
	printf("command %04x, status %04x, interrupt pin %u, line %u\n",
	       cfg[4] | cfg[5] << 8, cfg[6] | cfg[7] << 8, cfg[0x3d], cfg[0x3c]);
	for (p = cfg[0x34] & 0xfc; p && p + 2 <= (unsigned int)len && n++ < 48; p = cfg[p + 1] & 0xfc) {
		unsigned int id = cfg[p];

		printf("capability %#04x at %#04x: ", id, p);
		if (id == 0x01)
			printf("power management, version %u\n", cfg[p + 2] & 7);
		else if (id == 0x05)
			printf("MSI, %u vectors, %s-bit, %s\n", 1u << ((cfg[p + 2] >> 1) & 7),
			       cfg[p + 2] & 0x80 ? "64" : "32", cfg[p + 2] & 1 ? "enabled" : "disabled");
		else if (id == 0x11)
			printf("MSI-X, %u vectors\n", ((cfg[p + 2] | cfg[p + 3] << 8) & 0x7ff) + 1);
		else if (id == 0x10 && p + 0x14 <= (unsigned int)len) {
			uint32_t lcap = cfg[p + 0xc] | cfg[p + 0xd] << 8 | cfg[p + 0xe] << 16 | cfg[p + 0xf] << 24;
			unsigned int lsta = cfg[p + 0x12] | cfg[p + 0x13] << 8;

			printf("PCI Express, link capability gen%u x%u, status gen%u x%u\n",
			       lcap & 0xf, (lcap >> 4) & 0x3f, lsta & 0xf, (lsta >> 4) & 0x3f);
		} else
			printf("\n");
	}

	strcpy(strrchr(path, '/'), "/resource");
	f = fopen(path, "r");
	for (n = 0; f && n < 6 && fscanf(f, "%llx %llx %llx", &start, &end, &flags) == 3; n++)
		if (end > start)
			printf("BAR%u            %#llx size %#llx flags %#llx\n", n, start, end - start + 1, flags);
	if (f)
		fclose(f);
}

static int cmd_info(void)
{
	static const char *const state[] = { "halted", "booting", "initting", "running", "panic" };
	struct spurs_info i;

	open_dev();
	if (ioctl(fd, SPURS_IOC_INFO, &i))
		die("SPURS_IOC_INFO");
	printf("PCI id          %04x:%04x subsystem %04x:%04x revision %u\n", i.vendor, i.device,
	       i.subsys_vendor, i.subsys_device, i.revision);
	printf("SY_REVISION     %08x: %u SPEs, x%u PCIe lanes, SCP %s, memory %s\n", i.sy_revision,
	       i.num_spe, i.pcie_lanes, i.scp_type ? "?" : "MeP", i.mem_type ? "?" : "XDR");
	printf("codec units     %s%s%s%s\n", i.units & 1 ? "VIP (H.264/VC-1 decoder) " : "",
	       i.units & 2 ? "VDEC (MPEG-2 decoder) " : "", i.units & 4 ? "ENCM (MPEG-2 encoder) " : "",
	       i.units & 8 ? "ENCH (H.264 encoder)" : "");
	printf("BAR0            %#x bytes\n", i.bar_size);
	printf("firmware        %s, runtime version %08x, SLM %u MB, max transfer %u bytes\n",
	       i.fw_state < 5 ? state[i.fw_state] : "?", i.fw_version, i.slm_size * 64, i.max_transfer);
	pci_view();
	return 0;
}

static int cmd_boot(int force)
{
	struct spurs_boot b = { .flags = force ? SPURS_BOOT_FORCE : 0 };
	struct spurs_state st;
	int ret;

	open_dev();
	ret = ioctl(fd, SPURS_IOC_BOOT, &b);
	printf("boot %s, boot status %08x %08x\n", ret ? strerror(errno) : "ok", b.status[0], b.status[1]);
	if (!ioctl(fd, SPURS_IOC_STATE, &st))
		printf("state %u, clock divisor %u, alert %#x\n", st.fw_state, st.clk_mode, st.alert);
	return ret ? 1 : 0;
}

static void session_connect(void)
{
	struct spurs_cmd c;
	const uint32_t z = 0;

	if (sp3(&c, SP3_SESSION_CONNECT, &z, 1, 4))
		exit(1);
	printf("session connected: product %u.%u.%u build %u, command interface %u.%u\n",
	       rd32(c.data), rd32(c.data + 4), rd32(c.data + 8), rd32(c.data + 12),
	       rd32(c.data + 16), rd32(c.data + 20));
}

static int cmd_version(void)
{
	struct spurs_cmd c;
	const uint32_t z = 0;
	uint32_t sid;

	open_dev();
	if (!ioctl(fd, SPURS_IOC_SESSION_ID, &sid))
		printf("session id %u\n", sid);
	session_connect();
	if (sp3(&c, SP3_VERSION, &z, 1, 4))
		return 1;
	printf("version: product %u.%u.%u build %u, command interface %u.%u\n", rd32(c.data),
	       rd32(c.data + 4), rd32(c.data + 8), rd32(c.data + 12), rd32(c.data + 16), rd32(c.data + 20));
	return 0;
}

static void *aligned(size_t size)
{
	void *p;

	if (posix_memalign(&p, 4096, size))
		die("posix_memalign");
	memset(p, 0, size);
	return p;
}

/* memory object of size bytes, mapped for the SPEs; returns its name, *ea the EA */
static uint32_t mem_create(uint32_t attr, uint32_t size, uint32_t map_flags, uint32_t *ea)
{
	uint32_t w[6] = { attr, 0, 0, size, 0 }, name;

	if (sp3_word(SP3_MEMORY_CREATE, w, 5, 0x14, &name))
		exit(1);
	w[0] = name;
	w[1] = 0;		/* offset */
	w[2] = size;
	w[3] = 0;		/* address */
	w[4] = 0;		/* alignment */
	w[5] = map_flags;
	if (sp3_word(SP3_MEMORY_MAP, w, 6, 0x18, ea))
		exit(1);
	return name;
}

static void transfer(uint32_t name, void *buf, uint32_t size, int to_card)
{
	struct spurs_xfer x;
	const uint32_t w[9] = { to_card ? 1 : 2, name, 0, 0, 0, 0, size, 0, 0 };
	unsigned int i;

	memset(&x, 0, sizeof(x));
	x.addr = (uintptr_t)buf;
	x.size = size;
	x.dir = to_card ? SPURS_XFER_TO_CARD : SPURS_XFER_FROM_CARD;
	x.cmd.op = SP3_DATA_TRANSFER_R;
	x.cmd.len = 0x24;
	for (i = 0; i < 9; i++)
		wr32(x.cmd.data + 4 * i, w[i]);
	if (ioctl(fd, SPURS_IOC_XFER, &x))
		die("SPURS_IOC_XFER");
	if (x.cmd.status) {
		fprintf(stderr, "transfer: SP3 status %#x, driver status %#x\n", x.cmd.status, x.cmd.spd_status);
		exit(1);
	}
}

static int cmd_hello(const char *elf)
{
	uint32_t elf_name, elf_ea, res_name, res_ea, thread, w[8];
	uint32_t size, res_size = 4096;
	struct spurs_cmd c;
	uint8_t *img, *res;
	struct stat sb;
	int ef;

	ef = open(elf, O_RDONLY);
	if (ef < 0 || fstat(ef, &sb))
		die(elf);
	size = (sb.st_size + 127) & ~127u;
	img = aligned(size);
	if (read(ef, img, sb.st_size) != sb.st_size)
		die(elf);
	close(ef);
	if (memcmp(img, "\177ELF", 4) || img[18] != 0 || img[19] != 23) {
		fprintf(stderr, "%s: not an SPU ELF\n", elf);
		return 1;
	}

	open_dev();
	session_connect();
	/* HOST_EXECUTABLE: needed to delete the objects again */
	elf_name = mem_create(HOST(ATTR_W | ATTR_X) | SPE_MAPPED(ATTR_R), size, MAP_READ, &elf_ea);
	res_name = mem_create(HOST(ATTR_R | ATTR_X) | SPE_MAPPED(ATTR_R | ATTR_W), res_size,
			      MAP_READ | MAP_WRITE, &res_ea);
	printf("image %u bytes at EA %#x, result buffer at EA %#x\n", size, elf_ea, res_ea);
	transfer(elf_name, img, size, 1);

	/* thread: host read / write / execute, default loader, data {EA, size, 0} */
	memset(&c, 0, sizeof(c));
	c.op = SP3_THREAD_CREATE;
	c.len = 0xa0;
	wr32(c.data, HOST(ATTR_R | ATTR_W | ATTR_X));
	wr32(c.data + 0x1c, 12);
	wr32(c.data + 0x20, elf_ea);
	wr32(c.data + 0x24, size);
	if (ioctl(fd, SPURS_IOC_CMD, &c))
		die("thread create");
	if (c.status) {
		fprintf(stderr, "thread create: SP3 status %#x\n", c.status);
		return 1;
	}
	thread = rd32(c.data);

	/* run until it stops; r3 = { result EA (64 bit), size } */
	memset(&c, 0, sizeof(c));
	c.op = SP3_THREAD_RESUME;
	c.len = 0x20 + 0x30;
	wr32(c.data, thread);
	wr32(c.data + 4, RESUME_BLOCKING);
	wr32(c.data + 8, 0xffffffff);
	wr32(c.data + 0x1c, 0x30);
	wr32(c.data + 0x24, res_ea);
	wr32(c.data + 0x28, res_size);
	if (ioctl(fd, SPURS_IOC_CMD, &c))
		die("thread resume");
	printf("thread stopped: SP3 status %#x, reason %u, spu_status %08x (stop code %#x), npc %#x\n",
	       c.status, rd32(c.data + 0x18), rd32(c.data + 0x10), rd32(c.data + 0x10) >> 16,
	       rd32(c.data + 0x14));

	res = aligned(res_size);
	transfer(res_name, res, res_size, 0);
	printf("result: \"%.64s\", words %08x %08x %08x %08x\n", res, rd32(res + 64), rd32(res + 68),
	       rd32(res + 72), rd32(res + 76));

	w[0] = thread;
	sp3_word(SP3_THREAD_DELETE, w, 1, 4, NULL);
	w[0] = elf_ea;
	w[1] = 0;
	sp3_word(SP3_MEMORY_UNMAP, w, 2, 8, NULL);
	w[0] = res_ea;
	sp3_word(SP3_MEMORY_UNMAP, w, 2, 8, NULL);
	w[0] = elf_name;
	sp3_word(SP3_OBJECT_DELETE, w, 1, 4, NULL);
	w[0] = res_name;
	sp3_word(SP3_OBJECT_DELETE, w, 1, 4, NULL);
	return memcmp(res, "hello from the SpursEngine", 26) != 0;
}

static void usage(void)
{
	fprintf(stderr, "usage: spurs-bringup [-d /dev/spursN] info | boot [-f] | version | hello [spu.elf]\n");
	exit(2);
}

int main(int argc, char **argv)
{
	int a = 1;

	if (a + 1 < argc && !strcmp(argv[a], "-d")) {
		dev_path = argv[a + 1];
		a += 2;
	}
	if (a >= argc)
		usage();
	if (!strcmp(argv[a], "info"))
		return cmd_info();
	if (!strcmp(argv[a], "boot"))
		return cmd_boot(a + 1 < argc && !strcmp(argv[a + 1], "-f"));
	if (!strcmp(argv[a], "version"))
		return cmd_version();
	if (!strcmp(argv[a], "hello"))
		return cmd_hello(a + 1 < argc ? argv[a + 1] : "hello.elf");
	usage();
	return 2;
}
