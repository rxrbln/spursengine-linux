// SPDX-License-Identifier: GPL-2.0
/*
 * dav1d's post filter jobs (deblocking, CDEF, loop restoration; the PS3
 * tree's host build) run by the unmodified pf_spu on the SpursEngine, linked
 * with --wrap. The program sleeps on an event that host writes to its ring
 * do not raise, so every job gets a thread and a ring with the end behind it.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <map>
#include <memory>
#include <mutex>
#include <unistd.h>
#include "mirror.hpp"
extern "C" {
#include "config.h"
#include "src/lf_mask.h"
#include "src/spe/pf_spe.h"
}
#define SPE_RING_OFF 128	/* struct spe_ring: ea[] */

struct Backend {
	Card c;
	std::map<uintptr_t, std::unique_ptr<Region>> regions;
	std::unique_ptr<Program> prog;
	std::unique_ptr<Buf> ring, progress;
	unsigned long jobs[2] = {};
	uint64_t ticks[2] = {};

	Backend()
	{
		const char *dir = getenv("PS3_SPU_DIR");
		std::vector<uint8_t> z(4096);

		prog.reset(new Program(c, (std::string(dir ? dir : ".") + "/pf_spu").c_str()));
		ring.reset(new Buf(c, 4096));
		progress.reset(new Buf(c, 256));
		ring->write(z.data(), 4096);
	}
	~Backend()
	{
		fprintf(stderr, "card: %lu deblocking jobs %.1f ms, %lu stripe jobs %.1f ms (SPE time)\n", jobs[1],
			ticks[1] / 16666.667, jobs[0], ticks[0] / 16666.667);
	}
	Region &map(uint64_t p, size_t n, unsigned int el)
	{
		auto &r = regions[(uintptr_t)p];

		if (!r || r->size != n || r->el != el)
			r.reset(), r.reset(new Region(c, (void *)(uintptr_t)p, n, el));
		r->up();
		return *r;
	}
};

static Backend &be()
{
	static Backend b;

	return b;
}

static std::mutex lock;

static void run(Backend &b, struct pf_spe_job *j)
{
	struct pf_spe_job k = *j;
	const int sh = (j->h + 7) & ~7, ns = (j->h + 71) >> 6, map_rows = (j->h + 63) >> 6;
	const bool db = j->type == PF_JOB_DEBLOCK;
	std::vector<Region *> out;
	std::unique_ptr<Buf> lr[3], lut;

	for (int p = 0; p < 3; p++) {
		Region &r = b.map(j->pic[p], (size_t)j->stride[!!p] * (p ? sh / 2 : sh), 1);
		Region &l = b.map(j->lpf[p], (size_t)j->stride[!!p] * 4 * ns, 1);

		k.pic[p] = r.ea();
		k.lpf[p] = l.ea();
		out.push_back(&r);
		if (db)
			out.push_back(&l);
	}
	if (db) {
		const int sbsz = 32 >> !j->lf_sb128, top = j->lf_sby > 0, b4s = j->lf_b4_stride;
		const int n = std::min(j->lf_h4 - j->lf_sby * sbsz, sbsz);

		for (int i = 0; i < 2; i++)
			k.lf_level[i] = b.map(j->lf_level[i] - top * 2 * b4s,
					      (size_t)(top + (i ? (n + 1) / 2 : n)) * 2 * b4s, 1).ea() + top * 2 * b4s;

		/* only the filter masks of Av1Filter are read, 16 bit */
		k.lf_mask = b.map(j->lf_mask, sizeof(Av1Filter) * j->lf_sb128w, 2).ea();
		Av1FilterLUT u = *(const Av1FilterLUT *)(uintptr_t)j->lf_lut;

		swa(u.sharp);
		lut.reset(new Buf(b.c, sizeof(u)));
		lut->write(&u, sizeof(u));
		k.lf_lut = lut->ea;
	} else {
		k.cdef_map = b.map(j->cdef_map, sizeof(struct pf_cdef_blk) * j->sb64w * map_rows, 1).ea();
		for (int p = 0; p < 3; p++) {
			const struct pf_lr_unit *h = (const struct pf_lr_unit *)(uintptr_t)j->lr[p];
			std::vector<struct pf_lr_unit> u(h, h + (h ? j->lr_n[p] : 0));

			if (u.empty())
				continue;
			for (auto &x : u) {
				sw(x.x), sw(x.w);
				if (x.fn == PF_LR_WIENER)
					swa(x.params.filter[0]), swa(x.params.filter[1]);
				else
					sw(x.params.sgr.s0), sw(x.params.sgr.s1), sw(x.params.sgr.w0), sw(x.params.sgr.w1);
			}
			lr[p].reset(new Buf(b.c, u.size() * sizeof(u[0])));
			lr[p]->write(u.data(), u.size() * sizeof(u[0]));
			k.lr[p] = lr[p]->ea;
		}
	}

	/* the jobs come in order, what they wait for is done */
	const uint32_t need[33] = { j->need }, need2[32] = { j->need2 };

	b.progress->poke(0, need, 32);
	b.progress->poke(128, need2, 32);
	k.progress = b.progress->ea;
	k.progress2 = j->progress2 ? b.progress->ea + 128 : 0;

	sw(k.type), sw(k.need), sw(k.progress), sw(k.progress2), sw(k.need2);
	swa(k.pic), swa(k.lpf), sw(k.cdef_map), swa(k.lr);
	sw32(k.stride, k.lf_level);
	swa(k.lf_level), sw(k.lf_mask), sw(k.lf_lut);
	sw32(&k.lf_sby, k.pad);
	sw(k.status);

	Buf jb(b.c, sizeof(k));

	jb.write(&k, sizeof(k));
	const uint32_t ent[4] = { 0, jb.ea, 0, 0 }, idx[32] = { 0, 2 };

	b.ring->poke(SPE_RING_OFF, ent, 4);
	b.ring->poke(0, idx, 32);
	{
		Spe s(*b.prog, b.ring->ea);
		const struct spurs_stop st = s.wait();

		if (st.reason != SP3_STOP_APP_EXIT)
			throw std::runtime_error("pf_spu stopped: reason " + std::to_string(st.reason));
	}
	for (Region *r : out)
		r->down();
	jb.read(&k, sizeof(k));
	sw(k.status), swa(k.ticks);
	if (k.status)
		throw std::runtime_error("pf_spu job status " + std::to_string(k.status));
	j->status = 0;
	memcpy(j->ticks, k.ticks, sizeof(k.ticks));
	if (db)
		*(uint32_t *)(uintptr_t)j->progress = j->lf_sby + 1;
	b.jobs[db]++;
	b.ticks[db] += k.ticks[0];
}

extern "C" void __wrap_dav1d_spu_pf_host_job(struct pf_spe_job *j)
{
	std::lock_guard<std::mutex> g(lock);

	try {
		run(be(), j);
	} catch (const std::exception &e) {
		fprintf(stderr, "card: %s\n", e.what());
		_exit(3);
	}
}
