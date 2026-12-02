// SPDX-License-Identifier: GPL-2.0
/*
 * winboot-trace: runs the firmware boot code of the Windows MHX-C1 driver
 * (mhx_c1_krnl.sys, x64) under Unicorn against the real SpursEngine card
 * and logs every BAR0 access the vendor code makes.
 *
 * BAR0 is mapped straight into the emulator, so every guest load / store
 * reaches the card with its own width; DMA buffers are hugepages with real
 * bus addresses. Kernel and KMDF imports are stubs, interrupts are polled.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <unicorn/unicorn.h>

#include <atomic>
#include <cerrno>
#include <cinttypes>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <endian.h>
#include <fcntl.h>
#include <getopt.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

// guest layout; the BAR sits below the pool / DMA buffers like Windows'
// system PTE range below the nonpaged pool (memcpy 29b50 copies forward)
static const uint64_t IMG_BASE = 0x10000;
static const uint64_t STUB_BASE = 0x800000, STUB_SIZE = 0x20000;
static const uint64_t STACK_BASE = 0xa00000, STACK_SIZE = 0x100000;
static const uint64_t HEAP_BASE = 0x1000000, HEAP_SIZE = 0x1000000;
static const uint64_t DMA_BASE = 0x100000000ULL;
static const uint64_t MMIO_LOW = 0x40000000, MMIO_HIGH = 0x200000000ULL;
static const uint64_t HUGE = 2 << 20;

// vendor driver addresses (ImageBase 0x10000)
enum : uint64_t {
	K_SLOTS_BEGIN = 0x2c4c8, K_SLOTS_END = 0x2d010,
	K_WPP_SLOT0 = 0x2d280, K_WPP_SLOT1 = 0x2d288,
	K_WPP_HEAD = 0x2c1e0, K_GLOBALS = 0x2d060,
	F_D0ENTRY = 0x2fabc, F_ISR = 0x13758, F_DPC = 0x1380c,
	F_BOOTTIMER = 0x29290, F_BARWD = 0x15500, F_HEARTBEAT = 0x153dc,
	F_TRACE_WI = 0x26e68,
	BOOT_BEGIN = 0x195bb, BOOT_END = 0x1970e, BOOT_FAIL0 = 0x197db, BOOT_FAIL1 = 0x19718,
};

// registers
enum : uint32_t {
	R_SCPRST = 0x528000, R_SVR0 = 0x52800c, R_PHASE = 0x52d004, R_WINDOW = 0x530000,
	R_WINDOW_END = 0x533000, R_HOSTAT = 0x541004, R_OUTMB = 0x541024, R_INMB = 0x541030,
};

// device context offsets
enum : uint64_t {
	C_INTERRUPT = 0x0, C_QUEUE = 0x20, C_WAITLOCK = 0x40, C_WI_POSTBOOT = 0x48, C_WI_TRACE = 0x50,
	C_TIMER_BOOT = 0x78, C_TIMER_HB = 0x80, C_TIMER_BARWD = 0x88, C_MDL = 0x90,
	C_BUSIF = 0xc0, C_BUSCTX = 0xc8, C_SETBUS = 0xf0, C_GETBUS = 0xf8,
	C_BAR_PHYS = 0x100, C_BAR_LEN = 0x108, C_BAR_VA = 0x110,
	C_INIT = 0x120, C_EVENTS = 0x140, C_EVENT_COUNT = 0x160, C_DEBUG = 0x168, C_DEBUG_SIZE = 0x188,
	C_PLPOOL = 0x190, C_PL_TOTAL = 0x16d0, C_SPIN_16D8 = 0x16d8, C_CMDRING = 0x16e8,
	C_RESRING = 0x16f8, C_CMD_SLOTS = 0x1728, C_RES_SLOTS = 0x172c, C_SPIN_1730 = 0x1730,
	C_SPIN_2468 = 0x2468, C_PARAMS = 0x2470, C_STATE = 0x2528, C_SPIN_2538 = 0x2538,
	C_ENABLER_FW = 0x2540, C_BOOTDESC = 0x2548, C_CACHE = 0x2570, C_BOOTREQ = 0x26ac,
	C_MB5 = 0x26b0, C_SIZE = 0x26b8,
};

// opaque WDF handles
enum : uint64_t {
	H_DEVICE = 0xfdf0000000000010ULL, H_INTERRUPT, H_QUEUE, H_WAITLOCK, H_WI_POSTBOOT,
	H_WI_TRACE, H_TIMER_BOOT, H_TIMER_HB, H_TIMER_BARWD, H_SPIN, H_ENABLER_DATA,
	H_ENABLER_FW, H_TXN, H_REQUEST, H_COMMONBUF, H_MEMORY, H_BUSCTX,
};

struct Opts {
	std::string sys, fw = "/lib/firmware/spurs_engine.img", dev = "0000:02:00.0", log;
	unsigned sg_max = 0x1000, timeout_s = 30, observe_ms = 2000, poll_us = 20, cfg_ms = 5;
	bool sim = false, mmio_high = false, d0entry = true, verbose = false;
	std::vector<uint32_t> sim_requests;
} opt;

static uc_engine *uc;
static FILE *flog;
static struct timespec t0;
static uint64_t mmio_va;
static volatile uint8_t *bar;		// host mapping of BAR0
static size_t bar_len;
static uint64_t bar_phys;
static int cfg_fd = -1;
static std::atomic<bool> stop_req{false};

static double now()
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return (t.tv_sec - t0.tv_sec) + (t.tv_nsec - t0.tv_nsec) * 1e-9;
}

// window runs and HOSTAT polls are folded on stdout, the log file gets all
struct Run {
	uint32_t start, next, count;
	double t;
	uint64_t hash;
} run;
static unsigned hostat_idle;

static void flush_folded()
{
	if (run.count) {
		printf("%10.6f W  WIN+%#06x..%#06x 8 x%u (fnv %016" PRIx64 ")\n", run.t,
		       run.start - R_WINDOW, run.next - R_WINDOW, run.count, run.hash);
		run.count = 0;
	}
	if (hostat_idle) {
		printf("%10s    (%u HOSTAT polls read 0)\n", "", hostat_idle);
		hostat_idle = 0;
	}
}

static void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *fmt, ...)
{
	char buf[1024];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	flush_folded();
	double t = now();
	printf("%10.6f -- %s\n", t, buf);
	if (flog)
		fprintf(flog, "%10.6f -- %s\n", t, buf);
	fflush(stdout);
}

static std::string regname(uint32_t off)
{
	char b[32];

	switch (off) {
	case R_SCPRST: return "SCPRST";
	case R_SVR0: return "SVR0";
	case R_PHASE: return "RESET_PHASE";
	case R_HOSTAT: return "HOSTAT";
	}
	if (off >= R_OUTMB && off < R_OUTMB + 0x100 && !((off - R_OUTMB) & 0x1f))
		snprintf(b, sizeof(b), "OUT_MB%u", (off - R_OUTMB) / 0x20);
	else if (off >= R_INMB && off < R_INMB + 0x100 && !((off - R_INMB) & 0x1f))
		snprintf(b, sizeof(b), "IN_MB%u", (off - R_INMB) / 0x20);
	else if (off >= R_WINDOW && off < R_WINDOW_END)
		snprintf(b, sizeof(b), "WIN+%#x", off - R_WINDOW);
	else
		snprintf(b, sizeof(b), "%#x", off);
	return b;
}

// value in address order, i.e. the big-endian register value
static uint64_t be_value(uint64_t v, int size)
{
	switch (size) {
	case 2: return be16toh((uint16_t)v);
	case 4: return be32toh((uint32_t)v);
	case 8: return be64toh(v);
	}
	return v & 0xff;
}

static uint32_t bar_rd32(uint32_t off)
{
	return be32toh(*(volatile uint32_t *)(bar + off));
}

static void bar_wr32(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(bar + off) = htobe32(v);
	__sync_synchronize();
}

// --- simulation (no card): replays boot requests on mailbox 0
static size_t sim_next_req;
static bool sim_running;

static void sim_post_request()
{
	if (sim_next_req >= opt.sim_requests.size())
		return;
	bar_wr32(R_INMB, opt.sim_requests[sim_next_req++]);
	bar_wr32(R_HOSTAT, bar_rd32(R_HOSTAT) | 1);
}

static void hook_mmio(uc_engine *, uc_mem_type type, uint64_t addr, int size, int64_t value, void *)
{
	uint32_t off = addr - mmio_va;
	bool wr = type == UC_MEM_WRITE;
	uint64_t raw = size == 8 ? (uint64_t)value : (uint64_t)value & ((1ULL << (size * 8)) - 1);
	uint64_t v = be_value(raw, size);
	double t = now();

	if (flog)
		fprintf(flog, "%10.6f %c %-11s %d 0x%0*" PRIx64 "\n", t, wr ? 'W' : 'R',
			regname(off).c_str(), size, size * 2, v);
	if (!wr && off == R_HOSTAT && !v && !run.count) {
		hostat_idle++;
	} else if (wr && size == 8 && off >= R_WINDOW && off < R_WINDOW_END &&
		   run.count && off == run.next) {
		run.next += 8;
		run.count++;
		for (int i = 0; i < 8; i++)
			run.hash = (run.hash ^ ((v >> (56 - 8 * i)) & 0xff)) * 0x100000001b3ULL;
	} else {
		flush_folded();
		if (wr && size == 8 && off >= R_WINDOW && off < R_WINDOW_END) {
			run = {off, off + 8, 1, t, 0xcbf29ce484222325ULL};
			for (int i = 0; i < 8; i++)
				run.hash = (run.hash ^ ((v >> (56 - 8 * i)) & 0xff)) * 0x100000001b3ULL;
		} else {
			printf("%10.6f %c  %-11s %d 0x%0*" PRIx64 "\n", t, wr ? 'W' : 'R',
			       regname(off).c_str(), size, size * 2, v);
		}
	}
	if (opt.sim) {
		// reading an inbound mailbox clears its HOSTAT bit; an echo on mailbox 0 or
		// the reset release lets the next request come
		if (!wr && off >= R_INMB && off < R_INMB + 0x100 && !((off - R_INMB) & 0x1f))
			bar_wr32(R_HOSTAT, bar_rd32(R_HOSTAT) & ~(1u << ((off - R_INMB) / 0x20)));
		if (wr && size == 4 && off == R_SCPRST)
			sim_running = !v;
		if (wr && size == 4 && sim_running && (off == R_SCPRST || off == R_OUTMB))
			sim_post_request();
	}
}

// --- guest memory helpers
static uint64_t rd64(uint64_t va) { uint64_t v = 0; uc_mem_read(uc, va, &v, 8); return v; }
static uint32_t rd32(uint64_t va) { uint32_t v = 0; uc_mem_read(uc, va, &v, 4); return v; }
static void wr64(uint64_t va, uint64_t v) { uc_mem_write(uc, va, &v, 8); }
static void wr32(uint64_t va, uint32_t v) { uc_mem_write(uc, va, &v, 4); }
static void wr16(uint64_t va, uint16_t v) { uc_mem_write(uc, va, &v, 2); }
static uint64_t reg(int r) { uint64_t v = 0; uc_reg_read(uc, r, &v); return v; }
static void setreg(int r, uint64_t v) { uc_reg_write(uc, r, &v); }

static std::string rdstr(uint64_t va, size_t max = 512)
{
	std::string s;
	char c;

	while (va && s.size() < max && uc_mem_read(uc, va++, &c, 1) == UC_ERR_OK && c)
		s += c;
	return s;
}

// argument n (0-based) at a stub's entry: rcx, rdx, r8, r9, then the stack
static uint64_t arg(int n)
{
	static const int r[] = {UC_X86_REG_RCX, UC_X86_REG_RDX, UC_X86_REG_R8, UC_X86_REG_R9};

	return n < 4 ? reg(r[n]) : rd64(reg(UC_X86_REG_RSP) + 8 + 8 * n);
}

static uint64_t heap_top = HEAP_BASE;

static uint64_t heap_alloc(uint64_t size, uint64_t align = 16)
{
	uint64_t va = (heap_top + align - 1) & ~(align - 1);

	if (va + size > HEAP_BASE + HEAP_SIZE) {
		note("guest heap exhausted");
		exit(1);
	}
	heap_top = va + size;
	return va;
}

// --- DMA memory: hugepages with their physical (= bus) addresses
struct Dma {
	uint8_t *host = nullptr;
	size_t size = 0, top = 0;
	std::vector<uint64_t> phys;	// per 4 KB page
	long hp_saved = -1;
} dma;

static uint64_t dma_bus(uint64_t va)
{
	uint64_t o = va - DMA_BASE;

	return dma.phys.at(o >> 12) + (o & 0xfff);
}

// physically contiguous buffers must not cross a hugepage
static uint64_t dma_place(size_t &top, size_t size, bool contig)
{
	top = (top + 0xfff) & ~0xfffUL;
	if (contig && top / HUGE != (top + size - 1) / HUGE)
		top = (top + HUGE - 1) & ~(HUGE - 1);
	uint64_t o = top;
	top += size;
	return o;
}

static long read_long(const char *path)
{
	FILE *f = fopen(path, "r");
	long v = -1;

	if (f) {
		if (fscanf(f, "%ld", &v) != 1)
			v = -1;
		fclose(f);
	}
	return v;
}

static bool write_long(const char *path, long v)
{
	FILE *f = fopen(path, "w");

	if (!f)
		return false;
	bool ok = fprintf(f, "%ld\n", v) > 0;
	return fclose(f) == 0 && ok;
}

static const char NR_HUGE[] = "/proc/sys/vm/nr_hugepages";
static const char FREE_HUGE[] = "/sys/kernel/mm/hugepages/hugepages-2048kB/free_hugepages";

static bool dma_init(size_t size)
{
	size_t n = (size + HUGE - 1) / HUGE;

	dma.size = n * HUGE;
	if (opt.sim) {
		dma.host = (uint8_t *)mmap(nullptr, dma.size, PROT_READ | PROT_WRITE,
					   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		if (dma.host == MAP_FAILED)
			return false;
		for (size_t i = 0; i < dma.size >> 12; i++)
			dma.phys.push_back(0x80000000ULL + (i << 12));
		return true;
	}
	long fr = read_long(FREE_HUGE);
	if (fr < (long)n) {
		dma.hp_saved = read_long(NR_HUGE);
		if (dma.hp_saved < 0 || !write_long(NR_HUGE, dma.hp_saved + n - (fr > 0 ? fr : 0))) {
			fprintf(stderr, "cannot reserve %zu hugepages\n", n);
			return false;
		}
	}
	dma.host = (uint8_t *)mmap(nullptr, dma.size, PROT_READ | PROT_WRITE,
				   MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_POPULATE | MAP_LOCKED,
				   -1, 0);
	if (dma.host == MAP_FAILED) {
		perror("hugepage mmap");
		dma.host = nullptr;
		return false;
	}
	memset(dma.host, 0, dma.size);
	int fd = open("/proc/self/pagemap", O_RDONLY);
	if (fd < 0)
		return false;
	for (size_t i = 0; i < dma.size >> 12; i++) {
		uint64_t e = 0;

		if (pread(fd, &e, 8, ((uintptr_t)dma.host / 4096 + i) * 8) != 8 || !(e >> 63) ||
		    !(e & ((1ULL << 55) - 1))) {
			fprintf(stderr, "no physical address for DMA page %zu\n", i);
			close(fd);
			return false;
		}
		dma.phys.push_back((e & ((1ULL << 55) - 1)) << 12);
	}
	close(fd);
	return true;
}

static void dma_free()
{
	if (dma.host)
		munmap(dma.host, dma.size);
	dma.host = nullptr;
	if (dma.hp_saved >= 0)
		write_long(NR_HUGE, dma.hp_saved);
	dma.hp_saved = -1;
}

// --- card safety: SCP in reset on every exit path
static void hold_reset(const char *why)
{
	if (!bar)
		return;
	bar_wr32(R_SCPRST, 1);
	note("harness: W SCPRST = 1 (%s)", why);
}

static void fatal_signal(int sig)
{
	if (bar)
		*(volatile uint32_t *)(bar + R_SCPRST) = htobe32(1);
	if (dma.hp_saved >= 0)
		write_long(NR_HUGE, dma.hp_saved);
	signal(sig, SIG_DFL);
	raise(sig);
}

// --- PCI config space through sysfs
static bool cfg_read(unsigned off, void *buf, unsigned len)
{
	return cfg_fd >= 0 && pread(cfg_fd, buf, len, off) == (ssize_t)len;
}

static bool cfg_write(unsigned off, const void *buf, unsigned len)
{
	return cfg_fd >= 0 && pwrite(cfg_fd, buf, len, off) == (ssize_t)len;
}

// --- stubs: each one a 'ret' in the stub page, run by a code hook first
using Handler = std::function<void()>;
struct Stub {
	std::string name;
	Handler fn;
};
static std::unordered_map<uint64_t, Stub> stubs;
static uint64_t stub_top = STUB_BASE + 0x100;
static uint64_t HALT;
static std::map<std::string, unsigned> unhandled;

static void ret(uint64_t v) { setreg(UC_X86_REG_RAX, v); }

static uint64_t add_stub(const std::string &name, Handler fn)
{
	uint64_t va = stub_top;
	uint8_t c3 = 0xc3;

	stub_top += 16;
	uc_mem_write(uc, va, &c3, 1);
	stubs[va] = {name, fn};
	return va;
}

static void hook_stub(uc_engine *, uint64_t addr, uint32_t, void *)
{
	auto s = stubs.find(addr);

	if (s == stubs.end())
		return;
	if (s->second.fn) {
		s->second.fn();
	} else {
		if (!unhandled[s->second.name]++)
			note("unhandled %s(%#" PRIx64 ", %#" PRIx64 ", %#" PRIx64 ", %#" PRIx64 ") -> 0",
			     s->second.name.c_str(), arg(0), arg(1), arg(2), arg(3));
		ret(0);
	}
}

// vendor functions worth a line in the trace
static std::map<uint64_t, std::string> traced = {
	{0x12b9c, "reset_hold"}, {0x12a40, "reset_release"}, {0x13690, "mailbox_init"},
	{0x28858, "copy_boot_part"}, {0x27ed0, "boot_dma"}, {0x28594, "EvtProgramDma"},
	{0x28a0c, "boot_request"}, {0x28c88, "boot_done"}, {0x29104, "init_block"},
	{0x2955c, "complete_boot_ioctl"}, {0x15f10, "complete_request"}, {0x15008, "mb7_event"},
	{0x12d0c, "mb7_request"}, {0x12224, "force_d3"}, {0x25300, "events"},
	{0x26e68, "trace_print"}, {0x29290, "boot_timer"}, {0x15500, "bar_watchdog"},
	{0x26478, "notify"},
};

static bool boot_ioctl_failed;
static void hook_traced(uc_engine *, uint64_t addr, uint32_t, void *)
{
	if (addr == BOOT_FAIL0 || addr == BOOT_FAIL1) {
		boot_ioctl_failed = true;
		note("boot ioctl failed: status %#x",
		     (uint32_t)reg(addr == BOOT_FAIL0 ? UC_X86_REG_R14 : UC_X86_REG_RBX));
		uc_emu_stop(uc);
		return;
	}
	auto t = traced.find(addr);
	if (t != traced.end())
		note("%s(%#" PRIx64 ", %#" PRIx64 ", %#" PRIx64 ")", t->second.c_str(), arg(0), arg(1),
		     arg(2));
}

static bool fault;
static bool hook_invalid(uc_engine *, uc_mem_type type, uint64_t addr, int size, int64_t value, void *)
{
	note("guest fault: access type %d at %#" PRIx64 " size %d value %#" PRIx64 ", rip %#" PRIx64,
	     type, addr, size, (uint64_t)value, reg(UC_X86_REG_RIP));
	fault = true;
	return false;
}

// a guest call that runs too long is stopped from here
static std::atomic<double> call_started{0};

static void watchdog()
{
	while (!stop_req) {
		double s = call_started;

		if (s > 0 && now() - s > 10) {
			note("guest call takes > 10 s, stopping it");
			fault = true;
			uc_emu_stop(uc);
		}
		usleep(100000);
	}
}

static uint64_t run_guest(uint64_t begin, uint64_t until)
{
	call_started = now();
	uc_err e = uc_emu_start(uc, begin, until, 0, 0);
	call_started = 0;
	if (e != UC_ERR_OK) {
		note("emulation error: %s at rip %#" PRIx64, uc_strerror(e), reg(UC_X86_REG_RIP));
		fault = true;
	}
	return reg(UC_X86_REG_RAX);
}

// Microsoft x64 call: 32 bytes home space, further arguments on the stack
static uint64_t gcall(uint64_t fn, std::initializer_list<uint64_t> args)
{
	static const int r[] = {UC_X86_REG_RCX, UC_X86_REG_RDX, UC_X86_REG_R8, UC_X86_REG_R9};
	// rsp = 8 mod 16 at the entry, like after a call
	uint64_t rsp = ((STACK_BASE + STACK_SIZE - 0x1000) & ~0xfULL) - 0x100 - 8;
	int i = 0;

	wr64(rsp, HALT);
	for (uint64_t a : args) {
		if (i < 4)
			setreg(r[i], a);
		else
			wr64(rsp + 8 + 8 * i, a);
		i++;
	}
	setreg(UC_X86_REG_RSP, rsp);
	return run_guest(fn, HALT);
}

// --- WDF object model
static uint64_t ctx, globals, req_out;
static std::map<uint64_t, uint64_t> contexts;	// handle -> context
static bool dpc_pending, request_queued, postboot_queued;
static std::vector<uint64_t> workitems;
struct Timer {
	uint64_t fn;
	double due = -1, period = 0;
};
static std::map<uint64_t, Timer> timers;

static uint64_t handle_context(uint64_t h, uint64_t typeinfo)
{
	auto c = contexts.find(h);

	if (c != contexts.end())
		return c->second;
	uint64_t size = typeinfo ? rd64(typeinfo + 0x10) : 0x100;
	uint64_t va = heap_alloc(size ? size : 0x100);
	contexts[h] = va;
	return va;
}

struct Txn {
	uint64_t evt, dir, mdl, va, len, ctx;
} txn;
static uint64_t dma_cb_slot;	// callback pointer used by the Execute trampoline

static void kmdf_execute()
{
	uint64_t context = arg(2), sg, n = 0, rsp = reg(UC_X86_REG_RSP);
	std::vector<std::pair<uint64_t, uint32_t>> el;

	// scatter/gather list like the HAL's: contiguous runs up to sg_max bytes
	for (uint64_t va = txn.va, end = txn.va + txn.len; va < end;) {
		uint64_t pa = dma_bus(va);
		uint32_t len = std::min<uint64_t>(0x1000 - (va & 0xfff), end - va);

		if (!el.empty() && el.back().first + el.back().second == pa &&
		    el.back().second + len <= opt.sg_max)
			el.back().second += len;
		else
			el.push_back({pa, len});
		va += len;
	}
	if (el.empty()) {
		note("WdfDmaTransactionExecute: empty transfer");
		fault = true;
		uc_emu_stop(uc);
		return;
	}
	sg = heap_alloc(16 + 24 * el.size());
	wr32(sg, el.size());
	wr64(sg + 8, 0);
	for (auto &e : el) {
		wr64(sg + 16 + 24 * n, e.first);
		wr32(sg + 16 + 24 * n + 8, e.second);
		wr64(sg + 16 + 24 * n + 16, 0);
		n++;
	}
	note("WdfDmaTransactionExecute: %zu SG elements, first %#" PRIx64 "+%#x, last %#" PRIx64 "+%#x",
	     el.size(), el.front().first, el.front().second, el.back().first, el.back().second);
	wr64(dma_cb_slot, txn.evt);
	setreg(UC_X86_REG_RCX, H_TXN);
	setreg(UC_X86_REG_RDX, H_DEVICE);
	setreg(UC_X86_REG_R8, context);
	setreg(UC_X86_REG_R9, txn.dir);
	wr64(rsp - 0x18, sg);	// [rsp+0x28] of the callee
}

static uint64_t add_execute_trampoline()
{
	// sub rsp,0x38; call [rip+slot]; add rsp,0x38; xor eax,eax; ret
	uint8_t code[] = {0x48, 0x83, 0xec, 0x38, 0xff, 0x15, 0, 0, 0, 0,
			  0x48, 0x83, 0xc4, 0x38, 0x31, 0xc0, 0xc3};
	uint64_t va = (stub_top + 15) & ~15ULL;

	dma_cb_slot = va + 0x20;
	int32_t disp = dma_cb_slot - (va + 10);
	memcpy(code + 6, &disp, 4);
	uc_mem_write(uc, va, code, sizeof(code));
	stubs[va] = {"WdfDmaTransactionExecute", kmdf_execute};
	stubs[va + 10] = {"EvtProgramDma return", [] {
		note("EvtProgramDma returned %u", (unsigned)(reg(UC_X86_REG_RAX) & 0xff));
	}};
	stub_top = va + 0x30;
	return va;
}

static void timer_start(uint64_t h, int64_t due100ns)
{
	auto t = timers.find(h);

	if (t == timers.end()) {
		note("WdfTimerStart on unknown timer %#" PRIx64, h);
		return;
	}
	// negative: relative 100 ns units
	t->second.due = now() + (due100ns < 0 ? -due100ns : due100ns) * 1e-7;
	if (opt.verbose)
		note("timer %#" PRIx64 " due in %.3f s", h, t->second.due - now());
}

static void setup_kmdf()
{
	std::map<uint64_t, std::pair<std::string, Handler>> k = {
		{0x2ca70, {"WdfObjectGetTypedContextWorker", [] { ret(handle_context(arg(1), arg(2))); }}},
		{0x2c8a0, {"WdfInterruptAcquireLock", [] {}}},
		{0x2c8a8, {"WdfInterruptReleaseLock", [] {}}},
		{0x2c890, {"WdfInterruptQueueDpcForIsr", [] { dpc_pending = true; ret(1); }}},
		{0x2c8d8, {"WdfInterruptGetDevice", [] { ret(H_DEVICE); }}},
		{0x2ce00, {"WdfSpinLockAcquire", [] {}}},
		{0x2ce08, {"WdfSpinLockRelease", [] {}}},
		{0x2ce18, {"WdfTimerStart", [] { timer_start(arg(1), (int64_t)arg(2)); ret(0); }}},
		{0x2ce20, {"WdfTimerStop", [] {
			auto t = timers.find(arg(1));
			bool armed = t != timers.end() && t->second.due >= 0;
			if (armed)
				t->second.due = -1;
			ret(armed);
		}}},
		{0x2ce28, {"WdfTimerGetParentObject", [] { ret(H_DEVICE); }}},
		{0x2cde8, {"WdfWaitLockAcquire", [] { ret(0); }}},
		{0x2cdf0, {"WdfWaitLockRelease", [] {}}},
		{0x2cce8, {"WdfRequestForwardToIoQueue", [] { request_queued = true; ret(0); }}},
		{0x2c910, {"WdfIoQueueRetrieveNextRequest", [] {
			if (request_queued && arg(1) == H_QUEUE) {
				request_queued = false;
				wr64(arg(2), H_REQUEST);
				ret(0);
			} else {
				ret(0x8000001a);	// STATUS_NO_MORE_ENTRIES
			}
		}}},
		{0x2ccc8, {"WdfRequestGetFileObject", [] { ret(0); }}},
		{0x2d000, {"WdfWorkItemEnqueue", [] {
			uint64_t w = arg(1);
			note("WdfWorkItemEnqueue(%s)", w == H_WI_POSTBOOT ? "post-boot" :
			     w == H_WI_TRACE ? "trace print" : "?");
			if (w == H_WI_POSTBOOT)
				postboot_queued = true;
			else
				workitems.push_back(w);
		}}},
		{0x2c730, {"WdfDmaTransactionCreate", [] { wr64(arg(3), H_TXN); ret(0); }}},
		{0x2c738, {"WdfDmaTransactionInitialize", [] {
			txn = {arg(2), arg(3), arg(4), arg(5), arg(6), 0};
			note("WdfDmaTransactionInitialize: dir %" PRIu64 ", va %#" PRIx64 ", len %#" PRIx64,
			     txn.dir, txn.va, txn.len);
			ret(0);
		}}},
		{0x2c760, {"WdfDmaTransactionDmaCompletedWithLength", [] {
			if (arg(3))
				wr32(arg(3), 0);
			ret(1);
		}}},
		{0x2c768, {"WdfDmaTransactionDmaCompletedFinal", [] { ret(1); }}},
		{0x2caa0, {"WdfObjectDelete", [] {}}},
		{0x2c6e8, {"WdfDeviceResumeIdleNoTrack", [] {}}},
		{0x2cc68, {"WdfRequestCompleteWithInformation", [] {
			note("boot IOCTL request completed: status %#x, information %#" PRIx64,
			     (uint32_t)arg(2), arg(3));
		}}},
	};
	uint64_t exec = add_execute_trampoline();

	for (uint64_t a = K_SLOTS_BEGIN; a < K_SLOTS_END; a += 8) {
		auto i = k.find(a);
		char n[32];
		uint64_t s;

		if (a == 0x2c748) {
			s = exec;
		} else if (i != k.end()) {
			s = add_stub(i->second.first, i->second.second);
		} else {
			snprintf(n, sizeof(n), "kmdf_%" PRIx64, a);
			s = add_stub(n, nullptr);
		}
		wr64(a, s);
	}
	wr64(K_WPP_SLOT0, add_stub("WppTrace0", nullptr));
	wr64(K_WPP_SLOT1, add_stub("WppTrace1", nullptr));
	wr64(K_WPP_HEAD, K_WPP_HEAD);
	globals = heap_alloc(0x100);
	wr64(K_GLOBALS, globals);
	timers[H_TIMER_BOOT] = {F_BOOTTIMER};
	timers[H_TIMER_HB] = {F_HEARTBEAT};
	timers[H_TIMER_BARWD] = {F_BARWD};
}

// --- ntoskrnl / HAL imports
static void sleep_s(double s)
{
	struct timespec t = {(time_t)s, (long)((s - (time_t)s) * 1e9)};

	nanosleep(&t, nullptr);
}

static std::string fmt_guest(uint64_t fmt, int first)
{
	std::string f = rdstr(fmt), out;
	int a = first;

	for (size_t i = 0; i < f.size(); i++) {
		if (f[i] != '%') {
			out += f[i];
			continue;
		}
		std::string spec = "%";
		bool wide = false;
		while (++i < f.size() && strchr("-+ #0123456789.lhIwz", f[i])) {
			if (f[i] == 'I' && f.compare(i, 3, "I64") == 0) {
				i += 2;
				wide = true;
				continue;
			}
			if (f[i] == 'l' || f[i] == 'h' || f[i] == 'w' || f[i] == 'z')
				continue;
			spec += f[i];
		}
		if (i >= f.size())
			break;
		char c = f[i], buf[600];
		if (c == '%') {
			out += '%';
			continue;
		}
		uint64_t v = arg(a++);
		if (c == 's')
			snprintf(buf, sizeof(buf), (spec + "s").c_str(), rdstr(v).c_str());
		else if (c == 'p')
			snprintf(buf, sizeof(buf), "%#" PRIx64, v);
		else if (strchr("dixXuoc", c))
			snprintf(buf, sizeof(buf), (spec + (c == 'c' ? "c" : std::string("ll") + c)).c_str(),
				 c == 'c' ? (int)v : wide ? (long long)v : (long long)(int32_t)v);
		else
			snprintf(buf, sizeof(buf), "<%%%c>", c);
		out += buf;
	}
	while (!out.empty() && (out.back() == '\n' || out.back() == '\r'))
		out.pop_back();
	return out;
}

static std::map<std::string, Handler> imports = {
	{"KeStallExecutionProcessor", [] {
		double end = now() + (uint32_t)arg(0) * 1e-6;
		while (now() < end)
			;
	}},
	{"KeDelayExecutionThread", [] {
		int64_t t = (int64_t)rd64(arg(2));
		if (t < 0)
			sleep_s(-t * 1e-7);
		ret(0);
	}},
	{"DbgPrintEx", [] { note("DbgPrintEx: %s", fmt_guest(arg(2), 3).c_str()); ret(0); }},
	{"RtlAssert", [] {
		note("RtlAssert: %s at %s:%u", rdstr(arg(0)).c_str(), rdstr(arg(1)).c_str(), (unsigned)arg(2));
		fault = true;
		uc_emu_stop(uc);
	}},
	{"KeBugCheckEx", [] {
		note("KeBugCheckEx(%#" PRIx64 ", %#" PRIx64 ", %#" PRIx64 ", %#" PRIx64 ")",
		     arg(0), arg(1), arg(2), arg(3));
		fault = true;
		uc_emu_stop(uc);
	}},
	{"IoAllocateMdl", [] {
		uint64_t va = arg(0), len = (uint32_t)arg(1);
		uint64_t pages = ((va & 0xfff) + len + 0xfff) >> 12;
		uint64_t m = heap_alloc(0x30 + 8 * pages);
		wr16(m + 8, 0x30 + 8 * pages);
		wr64(m + 0x20, va & ~0xfffULL);
		wr32(m + 0x28, len);
		wr32(m + 0x2c, va & 0xfff);
		for (uint64_t i = 0; i < pages; i++)
			if ((va & ~0xfffULL) + (i << 12) >= DMA_BASE)
				wr64(m + 0x30 + 8 * i, dma_bus((va & ~0xfffULL) + (i << 12)) >> 12);
		note("IoAllocateMdl(%#" PRIx64 ", %#" PRIx64 ") = %#" PRIx64, va, len, m);
		ret(m);
	}},
	{"MmProbeAndLockPages", [] {}},
	{"MmUnlockPages", [] {}},
	{"IoFreeMdl", [] {}},
	{"ExAllocatePoolWithTag", [] { ret(heap_alloc(arg(1), 16)); }},
	{"ExFreePoolWithTag", [] {}},
	{"MmMapIoSpace", [] { ret(arg(0) == bar_phys ? mmio_va : 0); }},
	{"MmUnmapIoSpace", [] {}},
	{"IoWMIWriteEvent", [] { ret(0); }},
	{"MmGetSystemRoutineAddress", [] { ret(0); }},
};

static bool load_pe(const char *path)
{
	FILE *f = fopen(path, "rb");
	std::vector<uint8_t> img;

	if (!f) {
		perror(path);
		return false;
	}
	fseek(f, 0, SEEK_END);
	img.resize(ftell(f));
	fseek(f, 0, SEEK_SET);
	bool ok = fread(img.data(), 1, img.size(), f) == img.size();
	fclose(f);
	auto u = [&](size_t o, size_t n) {
		uint64_t v = 0;
		if (o + n <= img.size())
			memcpy(&v, img.data() + o, n);
		return v;
	};
	size_t pe = u(0x3c, 4), oh = pe + 24;
	if (!ok || u(0, 2) != 0x5a4d || u(pe, 4) != 0x4550 || u(oh, 2) != 0x20b || u(oh + 24, 8) != IMG_BASE) {
		fprintf(stderr, "%s: not the expected PE32+ image at base %#" PRIx64 "\n", path, IMG_BASE);
		return false;
	}
	uint64_t map_size = (u(oh + 56, 4) + 0xfff) & ~0xfffULL;
	unsigned nsec = u(pe + 6, 2), opt_size = u(pe + 20, 2);

	uc_mem_map(uc, IMG_BASE, map_size, UC_PROT_ALL);
	uc_mem_write(uc, IMG_BASE, img.data(), std::min<size_t>(u(oh + 60, 4), img.size()));
	for (unsigned i = 0; i < nsec; i++) {
		size_t s = oh + opt_size + 40 * i;
		uint64_t vsize = u(s + 8, 4), va = u(s + 12, 4), rsize = u(s + 16, 4), raw = u(s + 20, 4);
		uint64_t n = std::min(vsize ? vsize : rsize, rsize);

		if (n && raw + n <= img.size() && va + n <= map_size)
			uc_mem_write(uc, IMG_BASE + va, img.data() + raw, n);
	}
	// import directory: every IAT slot gets a named stub
	for (uint64_t d = IMG_BASE + u(oh + 120, 4); rd32(d + 12); d += 20) {
		uint64_t ilt = rd32(d), iat = rd32(d + 16);

		for (uint64_t k = 0;; k++) {
			uint64_t e = rd64(IMG_BASE + (ilt ? ilt : iat) + 8 * k);
			if (!e)
				break;
			std::string fn = e >> 63 ? "ordinal" : rdstr(IMG_BASE + (uint32_t)e + 2);
			auto h = imports.find(fn);
			wr64(IMG_BASE + iat + 8 * k, add_stub(fn, h != imports.end() ? h->second : nullptr));
		}
		if (opt.verbose)
			note("imports from %s patched", rdstr(IMG_BASE + rd32(d + 12)).c_str());
	}
	return true;
}

// --- firmware payload into the cache, all common buffers in DMA memory
// common buffer record fields in the device context: handle, size, va, bus
struct Buf {
	uint64_t h, sz, va, bus, size, off;
};

static bool setup_memory(const std::vector<uint8_t> &payload)
{
	const uint64_t cache_size = 0x208400, pl_units = 64, pl_unit = 0x4080;
	std::vector<Buf> bufs = {
		{C_BOOTDESC, C_BOOTDESC + 8, C_BOOTDESC + 0x10, C_BOOTDESC + 0x18, 0x4180, 0},
		{C_INIT, C_INIT + 8, C_INIT + 0x10, C_INIT + 0x18, 0x400, 0},
		{C_EVENTS, C_EVENTS + 8, C_EVENTS + 0x10, C_EVENTS + 0x18, 0xf80, 0},
		{C_DEBUG, C_DEBUG + 8, C_DEBUG + 0x10, C_DEBUG + 0x18, 0x1000, 0},
		{C_CMDRING, C_CMDRING + 8, C_CMDRING + 0x20, C_CMDRING + 0x28, 0x2000, 0},
		{C_RESRING, C_RESRING + 8, C_RESRING + 0x20, C_RESRING + 0x28, 0x2000, 0},
		{C_PLPOOL, C_PLPOOL + 8, C_PLPOOL + 0x10, C_PLPOOL + 0x18, pl_units * pl_unit, 0},
	};
	size_t top = 0;
	uint64_t cache = dma_place(top, cache_size, false);

	for (auto &b : bufs)
		b.off = dma_place(top, b.size, true);
	if (!dma_init(top))
		return false;
	uc_mem_map_ptr(uc, DMA_BASE, dma.size, UC_PROT_READ | UC_PROT_WRITE, dma.host);
	cache += DMA_BASE;
	memcpy(dma.host + (cache - DMA_BASE), payload.data(), payload.size());

	ctx = heap_alloc(C_SIZE, 0x1000);
	contexts[H_DEVICE] = ctx;
	wr64(ctx + C_INTERRUPT, H_INTERRUPT);
	wr64(ctx + C_QUEUE, H_QUEUE);
	wr64(ctx + C_WAITLOCK, H_WAITLOCK);
	wr64(ctx + C_WI_POSTBOOT, H_WI_POSTBOOT);
	wr64(ctx + C_WI_TRACE, H_WI_TRACE);
	wr64(ctx + C_TIMER_BOOT, H_TIMER_BOOT);
	wr64(ctx + C_TIMER_HB, H_TIMER_HB);
	wr64(ctx + C_TIMER_BARWD, H_TIMER_BARWD);
	wr64(ctx + C_ENABLER_FW, H_ENABLER_FW);
	for (uint64_t o : {C_SPIN_16D8, C_SPIN_1730, C_SPIN_2468, C_SPIN_2538})
		wr64(ctx + o, H_SPIN);
	wr64(ctx + C_BAR_PHYS, bar_phys);
	wr64(ctx + C_BAR_LEN, 0x800000);
	wr64(ctx + C_BAR_VA, mmio_va);

	// BUS_INTERFACE_STANDARD: GetBusData / SetBusData on the real config space
	wr16(ctx + C_BUSIF, 0x40);
	wr16(ctx + C_BUSIF + 2, 1);
	wr64(ctx + C_BUSCTX, H_BUSCTX);
	auto busdata = [](bool set) {
		uint64_t buf = arg(2);
		uint32_t off = arg(3), len = arg(4);
		std::vector<uint8_t> b(len);
		bool ok;
		if (set) {
			uc_mem_read(uc, buf, b.data(), len);
			ok = cfg_write(off, b.data(), len);
		} else {
			ok = cfg_read(off, b.data(), len);
			uc_mem_write(uc, buf, b.data(), len);
		}
		uint64_t v = 0;
		memcpy(&v, b.data(), std::min<uint32_t>(len, 8));
		if (opt.verbose || set || off != 0x10)
			note("%sBusData(config %#x, %u) %s %#" PRIx64, set ? "Set" : "Get", off, len,
			     set ? "<-" : "->", v);
		ret(ok ? len : 0);
	};
	wr64(ctx + C_SETBUS, add_stub("SetBusData", [=] { busdata(true); }));
	wr64(ctx + C_GETBUS, add_stub("GetBusData", [=] { busdata(false); }));

	// common buffer records {handle, size, va, bus}
	for (auto &b : bufs) {
		wr64(ctx + b.h, H_COMMONBUF);
		wr64(ctx + b.sz, b.size);
		wr64(ctx + b.va, DMA_BASE + b.off);
		wr64(ctx + b.bus, dma_bus(DMA_BASE + b.off));
		note("DMA ctx+%#06" PRIx64 ": %#7" PRIx64 " bytes at bus %#" PRIx64, b.h, b.size,
		     dma_bus(DMA_BASE + b.off));
	}
	wr32(ctx + C_EVENT_COUNT, 0x1f);
	wr32(ctx + C_DEBUG_SIZE, 0x1000);
	wr32(ctx + C_PLPOOL + 0x20, pl_units);
	wr32(ctx + C_PL_TOTAL, pl_units);
	wr32(ctx + C_CMD_SLOTS, 8);
	wr32(ctx + C_RES_SLOTS, 8);
	for (unsigned i = 0; i < 8; i++)
		wr16(rd64(ctx + C_RESRING + 0x20) + i * 0x400, 0xffff);

	// firmware cache (WdfMemoryCreate, 128-byte aligned pointer) after the cache IOCTL
	wr64(ctx + C_CACHE, H_MEMORY);
	wr64(ctx + C_CACHE + 8, cache);
	wr64(ctx + C_CACHE + 0x10, cache);
	wr64(ctx + C_CACHE + 0x18, 0);
	wr64(ctx + C_CACHE + 0x20, payload.size());
	note("firmware cache at bus %#" PRIx64 ", payload %#zx bytes", dma_bus(cache), payload.size());

	// driver parameters, defaults of the registry-less install
	static const uint32_t params[] = {
		8, 1, 0, 120000, 10000, 0, 120, 10, 0,		// 0x2470: clk_mode .. wdt_disable
		8, 1, 0, 120000, 10000, 0, 120, 10, 0,		// 0x2494: current copies
		16, 64, 0, 0, 0, 15000, 0, 1000, 0, 1, 0,	// 0x24b8: max_count .. xdr_test
	};
	for (unsigned i = 0; i < sizeof(params) / 4; i++)
		wr32(ctx + C_PARAMS + 4 * i, params[i]);

	// boot IOCTL request: its context +0x60 points to the 0x20-byte output
	req_out = heap_alloc(0x20);
	contexts[H_REQUEST] = heap_alloc(0xb8);
	wr64(contexts[H_REQUEST] + 0x60, req_out);
	return true;
}

static bool setup_card()
{
	std::string sysdir = "/sys/bus/pci/devices/" + opt.dev;

	if (opt.sim) {
		bar_len = 0x800000;
		bar = (volatile uint8_t *)mmap(nullptr, bar_len, PROT_READ | PROT_WRITE,
					       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		bar_phys = 0xfd000000;
		return bar != MAP_FAILED;
	}
	if (access("/sys/module/spurs", F_OK) == 0) {
		fprintf(stderr, "spurs module is loaded, rmmod it first\n");
		return false;
	}
	cfg_fd = open((sysdir + "/config").c_str(), O_RDWR);
	uint32_t id = 0;
	uint16_t cmd = 0;
	if (!cfg_read(0, &id, 4) || id != 0x01ba102f) {
		fprintf(stderr, "%s: no SpursEngine (id %08x)\n", opt.dev.c_str(), id);
		return false;
	}
	// memory + bus master, INTx disabled: nobody handles the shared IRQ
	cfg_read(4, &cmd, 2);
	uint16_t ncmd = cmd | 0x406;
	cfg_write(4, &ncmd, 2);
	note("config COMMAND %#06x -> %#06x", cmd, ncmd);

	FILE *f = fopen((sysdir + "/resource").c_str(), "r");
	unsigned long long s = 0, e = 0;
	if (!f || fscanf(f, "%llx %llx", &s, &e) != 2 || !s) {
		fprintf(stderr, "BAR0 not assigned\n");
		if (f)
			fclose(f);
		return false;
	}
	fclose(f);
	bar_phys = s;
	bar_len = e - s + 1;
	int fd = open((sysdir + "/resource0").c_str(), O_RDWR | O_SYNC);
	if (fd < 0 || bar_len < 0x800000) {
		perror("resource0");
		return false;
	}
	void *p = mmap(nullptr, bar_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	close(fd);
	if (p == MAP_FAILED) {
		perror("BAR0 mmap");
		return false;
	}
	bar = (volatile uint8_t *)p;
	note("BAR0 %#" PRIx64 " len %#zx, SCPRST %#x, HOSTAT %#x", bar_phys, bar_len,
	     bar_rd32(R_SCPRST), bar_rd32(R_HOSTAT));
	return true;
}

static std::vector<uint8_t> read_payload(const char *path)
{
	FILE *f = fopen(path, "rb");
	std::vector<uint8_t> d;

	if (!f) {
		perror(path);
		return d;
	}
	fseek(f, 0, SEEK_END);
	d.resize(ftell(f));
	fseek(f, 0, SEEK_SET);
	if (fread(d.data(), 1, d.size(), f) != d.size() || d.size() <= 0x40 ||
	    memcmp(d.data(), "SPURS", 5) || d[0x10] != '0' || d.size() - 0x40 > 0x208000) {
		fprintf(stderr, "%s: not a SpursEngine firmware image\n", path);
		d.clear();
	} else {
		d.erase(d.begin(), d.begin() + 0x40);
	}
	fclose(f);
	return d;
}

static void dump(const char *what, uint64_t va, size_t len)
{
	std::vector<uint8_t> b(len);
	std::string line;
	char h[8];

	uc_mem_read(uc, va, b.data(), len);
	for (size_t i = 0; i < len; i += 32) {
		line.clear();
		for (size_t j = i; j < std::min(len, i + 32); j++) {
			snprintf(h, sizeof(h), "%s%02x", j % 4 || j == i ? "" : " ", b[j]);
			line += h;
		}
		note("%s +%#05zx: %s", what, i, line.c_str());
	}
}

// config space watch: the card resets its PCIe function after a failed boot
struct CfgSnap {
	uint32_t id, cmdsts, bar0, bar1;
	bool operator!=(const CfgSnap &o) const { return memcmp(this, &o, sizeof(*this)); }
};

static CfgSnap cfg_snap()
{
	CfgSnap s = {};

	cfg_read(0, &s.id, 4);
	cfg_read(4, &s.cmdsts, 4);
	cfg_read(0x10, &s.bar0, 4);
	cfg_read(0x14, &s.bar1, 4);
	return s;
}

static void usage()
{
	fprintf(stderr,
		"usage: winboot-trace --sys mhx_c1_krnl.sys [options]\n"
		"  --fw PATH         firmware image (default /lib/firmware/spurs_engine.img)\n"
		"  --dev BDF         PCI device (default 0000:02:00.0)\n"
		"  --log PATH        full access log (every access)\n"
		"  --sg BYTES        max scatter/gather element (default 4096)\n"
		"  --timeout S       boot wait (default 30)\n"
		"  --observe MS      keep polling after the boot ended (default 2000)\n"
		"  --poll US         ISR poll interval (default 20)\n"
		"  --cfg-poll MS     config space watch interval, 0 off (default 5)\n"
		"  --mmio-high       BAR above the DMA buffers (memcpy copies backwards)\n"
		"  --no-d0entry      skip EvtDeviceD0Entry\n"
		"  --sim REQ,...     no card: anonymous BAR, replay these boot requests\n"
		"  -v                verbose\n");
	exit(2);
}

int main(int argc, char **argv)
{
	static const struct option lo[] = {
		{"sys", 1, 0, 's'}, {"fw", 1, 0, 'f'}, {"dev", 1, 0, 'd'}, {"log", 1, 0, 'l'},
		{"sg", 1, 0, 'g'}, {"timeout", 1, 0, 't'}, {"observe", 1, 0, 'o'}, {"poll", 1, 0, 'p'},
		{"cfg-poll", 1, 0, 'c'}, {"mmio-high", 0, 0, 'H'}, {"no-d0entry", 0, 0, 'D'},
		{"sim", 1, 0, 'S'}, {0, 0, 0, 0},
	};
	int c;

	clock_gettime(CLOCK_MONOTONIC, &t0);
	while ((c = getopt_long(argc, argv, "v", lo, nullptr)) != -1) {
		switch (c) {
		case 's': opt.sys = optarg; break;
		case 'f': opt.fw = optarg; break;
		case 'd': opt.dev = optarg; break;
		case 'l': opt.log = optarg; break;
		case 'g': opt.sg_max = strtoul(optarg, nullptr, 0); break;
		case 't': opt.timeout_s = strtoul(optarg, nullptr, 0); break;
		case 'o': opt.observe_ms = strtoul(optarg, nullptr, 0); break;
		case 'p': opt.poll_us = strtoul(optarg, nullptr, 0); break;
		case 'c': opt.cfg_ms = strtoul(optarg, nullptr, 0); break;
		case 'H': opt.mmio_high = true; break;
		case 'D': opt.d0entry = false; break;
		case 'S':
			opt.sim = true;
			for (char *p = optarg; *p;) {
				opt.sim_requests.push_back(strtoul(p, &p, 0));
				if (*p == ',')
					p++;
			}
			break;
		case 'v': opt.verbose = true; break;
		default: usage();
		}
	}
	if (opt.sys.empty() || opt.sg_max < 0x1000 || opt.sg_max & 0x7f)
		usage();
	if (!opt.log.empty() && !(flog = fopen(opt.log.c_str(), "w"))) {
		perror(opt.log.c_str());
		return 1;
	}
	std::vector<uint8_t> payload = read_payload(opt.fw.c_str());
	if (payload.empty())
		return 1;
	mmio_va = opt.mmio_high ? MMIO_HIGH : MMIO_LOW;

	for (int s : {SIGINT, SIGTERM, SIGHUP})
		signal(s, [](int) { stop_req = true; });
	for (int s : {SIGSEGV, SIGBUS, SIGABRT, SIGFPE})
		signal(s, fatal_signal);

	if (uc_open(UC_ARCH_X86, UC_MODE_64, &uc) != UC_ERR_OK)
		return 1;
	uint64_t cr0 = (reg(UC_X86_REG_CR0) | 2) & ~4ULL, cr4 = reg(UC_X86_REG_CR4) | 0x600;
	setreg(UC_X86_REG_CR0, cr0);
	setreg(UC_X86_REG_CR4, cr4);
	setreg(UC_X86_REG_CR8, 0);
	uc_mem_map(uc, STUB_BASE, STUB_SIZE, UC_PROT_ALL);
	uc_mem_map(uc, STACK_BASE, STACK_SIZE, UC_PROT_READ | UC_PROT_WRITE);
	uc_mem_map(uc, HEAP_BASE, HEAP_SIZE, UC_PROT_READ | UC_PROT_WRITE);
	HALT = STUB_BASE;
	{
		uint8_t hlt = 0xf4;
		uc_mem_write(uc, HALT, &hlt, 1);
	}
	if (!load_pe(opt.sys.c_str()))
		return 1;

	int ret_code = 1;
	uc_hook hh;
	if (!setup_card())
		goto out;
	uc_mem_map_ptr(uc, mmio_va, 0x800000, UC_PROT_READ | UC_PROT_WRITE, (void *)bar);
	uc_hook_add(uc, &hh, UC_HOOK_CODE, (void *)hook_stub, nullptr, STUB_BASE, STUB_BASE + STUB_SIZE - 1);
	uc_hook_add(uc, &hh, UC_HOOK_MEM_WRITE, (void *)hook_mmio, nullptr, mmio_va, mmio_va + 0x7fffff);
	uc_hook_add(uc, &hh, UC_HOOK_MEM_READ_AFTER, (void *)hook_mmio, nullptr, mmio_va, mmio_va + 0x7fffff);
	uc_hook_add(uc, &hh, UC_HOOK_MEM_INVALID, (void *)hook_invalid, nullptr, 1, 0);
	traced[BOOT_FAIL0] = "";
	traced[BOOT_FAIL1] = "";
	for (auto &t : traced)
		uc_hook_add(uc, &hh, UC_HOOK_CODE, (void *)hook_traced, nullptr, t.first, t.first);
	setup_kmdf();
	if (!setup_memory(payload))
		goto out;

	{
		std::thread wd(watchdog);
		CfgSnap cfg = cfg_snap();
		double last_cfg = 0, end, obs_end = -1;
		uint32_t state = 0, req = 0, mb5 = 0;

		if (opt.d0entry) {
			note("EvtDeviceD0Entry");
			gcall(F_D0ENTRY, {H_DEVICE, 5});
		}
		// boot IOCTL 195bb..1970e: watchdog timer, reset hold, state 1, forward the
		// request, boot part copy, DMA descriptors, boot timer, reset release
		note("boot IOCTL");
		setreg(UC_X86_REG_RSI, ctx);
		setreg(UC_X86_REG_RDI, 0);
		setreg(UC_X86_REG_RBX, H_REQUEST);
		setreg(UC_X86_REG_R15, H_REQUEST);
		setreg(UC_X86_REG_RSP, (STACK_BASE + STACK_SIZE - 0x1000) & ~0xfULL);
		uint64_t r = run_guest(BOOT_BEGIN, BOOT_END);
		if (fault || boot_ioctl_failed) {
			note("boot IOCTL did not reach the reset release");
			stop_req = true;
		} else {
			uint32_t n = rd32(ctx + 0x2568) / 32;
			uint64_t list = rd64(ctx + C_BOOTDESC + 0x10);
			note("reset_release returned %#x, descriptor list %u bytes", (uint32_t)r,
			     rd32(ctx + 0x2568));
			dump("descriptor 0", list, 32);
			for (uint32_t i = 1; i < n; i++)
				if (rd32(list + 32 * i) == 0)
					dump(("descriptor " + std::to_string(i)).c_str(), list + 32 * i, 32);
		}

		end = now() + opt.timeout_s;
		while (!stop_req && !fault) {
			double t = now();

			// after the boot only the config space is watched
			if (obs_end < 0 && gcall(F_ISR, {H_INTERRUPT, 0}) & 0xff && dpc_pending) {
				dpc_pending = false;
				gcall(F_DPC, {H_INTERRUPT, H_DEVICE});
			}
			for (auto &tm : timers) {
				if (obs_end >= 0 || tm.second.due < 0 || t < tm.second.due)
					continue;
				tm.second.due = tm.first == H_TIMER_BARWD ? t + rd32(ctx + 0x24d4) * 1e-3 : -1;
				gcall(tm.second.fn, {tm.first});
			}
			while (obs_end < 0 && !workitems.empty()) {
				uint64_t w = workitems.front();
				workitems.erase(workitems.begin());
				if (w == H_WI_TRACE)
					gcall(F_TRACE_WI, {w});
			}
			uint32_t s = rd32(ctx + C_STATE), q = rd32(ctx + C_BOOTREQ), m = rd32(ctx + C_MB5);
			if (s != state || q != req || m != mb5) {
				note("device state %u, boot request %#010x, mailbox 5 %#x", s, q, m);
				state = s, req = q, mb5 = m;
			}
			if (opt.cfg_ms && !opt.sim && t - last_cfg >= opt.cfg_ms * 1e-3) {
				CfgSnap n = cfg_snap();
				if (n != cfg)
					note("config space: id %08x cmd/sts %08x BAR0 %08x BAR1 %08x", n.id,
					     n.cmdsts, n.bar0, n.bar1);
				cfg = n;
				last_cfg = t;
			}
			if (obs_end < 0 && (postboot_queued || (s != 1 && s != 2) || t > end)) {
				note("%s, observing %u ms", postboot_queued ? "boot complete" :
				     t > end ? "timeout" : "boot ended", opt.observe_ms);
				if (postboot_queued)
					hold_reset("boot complete");
				obs_end = t + opt.observe_ms * 1e-3;
			}
			if (obs_end >= 0 && t > obs_end)
				break;
			if (opt.poll_us)
				usleep(opt.poll_us);
		}
		if (rd32(ctx + C_STATE) >= 2 || postboot_queued) {
			dump("init block", rd64(ctx + C_INIT + 0x10), 0x80);
			dump("init reply", rd64(ctx + C_INIT + 0x10) + 0x200, 0x20);
		}
		note("boot output: status %#06x, version %#x, limit %#x, boot status %#x %#x",
		     rd32(req_out) & 0xffff, rd32(req_out + 8), rd32(req_out + 0xc), rd32(req_out + 0x10),
		     rd32(req_out + 0x14));
		ret_code = 0;
		stop_req = true;
		wd.join();
	}
out:
	hold_reset("exit");
	flush_folded();
	dma_free();
	for (auto &u : unhandled)
		note("unhandled %s called %u times", u.first.c_str(), u.second);
	if (flog)
		fclose(flog);
	return ret_code;
}
