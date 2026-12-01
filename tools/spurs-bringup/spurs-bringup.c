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
#include <sys/stat.h>
#include <unistd.h>
#include "spurs.h"

static const char *dev_path = "/dev/spurs0";
static struct spurs *sp;

static void die(const char *what)
{
	fprintf(stderr, "%s: %s\n", what, strerror(errno));
	exit(1);
}

static void check(const char *what, int ret)
{
	if (ret) {
		fprintf(stderr, "%s: %s (%d)\n", what, spurs_strerror(ret), ret);
		exit(1);
	}
}

static void open_dev(void)
{
	sp = spurs_open_path(dev_path);
	if (!sp)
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
	check("info", spurs_info(sp, &i));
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
	struct spurs_state st;
	uint32_t status[2];
	int ret;

	open_dev();
	ret = spurs_boot(sp, force ? SPURS_BOOT_FORCE : 0, status);
	printf("boot %s, boot status %08x %08x\n", spurs_strerror(ret), status[0], status[1]);
	if (!spurs_state(sp, &st))
		printf("state %u, clock divisor %u, alert %#x\n", st.fw_state, st.clk_mode, st.alert);
	return ret ? 1 : 0;
}

static void print_version(const char *what, const uint32_t *v)
{
	printf("%s: product %u.%u.%u build %u, command interface %u.%u\n", what, v[0], v[1], v[2],
	       v[3], v[4], v[5]);
}

static int cmd_version(void)
{
	uint32_t v[6];

	open_dev();
	check("session connect", spurs_connect(sp, v));
	print_version("session connected", v);
	check("version", spurs_version(sp, v));
	print_version("version", v);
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

static int cmd_hello(const char *elf)
{
	uint32_t res_name, res_ea, thread, res_size = 4096;
	struct spurs_program prog;
	struct spurs_stop st;
	uint8_t data[0x30];
	uint8_t *res;
	int ret;

	open_dev();
	check("session connect", spurs_connect(sp, NULL));
	check(elf, spurs_program_load_file(sp, elf, &prog));
	/* HOST_EXECUTABLE: needed to delete the object again */
	check("memory create", spurs_mem_create(sp, SP3_HOST(SP3_R | SP3_X) | SP3_SPE_MAPPED(SP3_R | SP3_W),
						res_size, 0, &res_name));
	check("memory map", spurs_mem_map(sp, res_name, 0, res_size, SP3_MAP_READ | SP3_MAP_WRITE, &res_ea));
	printf("image %u bytes at EA %#x, result buffer at EA %#x\n", prog.size, prog.ea, res_ea);

	check("thread create", spurs_thread_create(sp, SP3_HOST(SP3_R | SP3_W | SP3_X), prog.ea, prog.size,
						   0, &thread));
	/* run until it stops; r3 = { result EA (64 bit), size } */
	memset(data, 0, sizeof(data));
	spurs_put_be32(data + 4, res_ea);
	spurs_put_be32(data + 8, res_size);
	ret = spurs_thread_resume(sp, thread, 1, data, sizeof(data), &st);
	printf("thread stopped: %s, reason %u, spu_status %08x (stop code %#x), npc %#x\n",
	       spurs_strerror(ret), st.reason, st.spu_status, st.spu_status >> 16, st.npc);

	res = aligned(res_size);
	check("read result", spurs_read(sp, res_name, 0, res, res_size));
	printf("result: \"%.64s\", words %08x %08x %08x %08x\n", res, spurs_be32(res + 64),
	       spurs_be32(res + 68), spurs_be32(res + 72), spurs_be32(res + 76));

	spurs_thread_delete(sp, thread);
	spurs_mem_unmap(sp, res_ea);
	spurs_object_delete(sp, res_name);
	spurs_program_unload(sp, &prog);
	spurs_close(sp);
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
