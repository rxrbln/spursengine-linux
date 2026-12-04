// SPDX-License-Identifier: GPL-2.0
/*
 * dav1d's reconstruction and post filter jobs (the PS3 tree's host build)
 * run one by one by the unmodified rc_spu and pf_spu on the SpursEngine,
 * linked with --wrap. The program sleeps on an event that host writes to its ring
 * do not raise, so every job gets a thread and a ring with the end behind it.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <map>
#include <memory>
#include <mutex>
#include <unistd.h>
#include "av1pack.hpp"
extern "C" {
#include "src/lf_mask.h"
#include "src/spe/pf_spe.h"
}
#define SPE_RING_OFF 128	/* struct spe_ring: ea[] */

struct Backend {
	Card c;
	std::map<uintptr_t, std::unique_ptr<Region>> regions;
	std::unique_ptr<Program> prog, rc;
	std::unique_ptr<Buf> ring, progress, claim, col, rows;
	unsigned long jobs[4] = {};
	uint64_t ticks[4] = {};

	Backend()
	{
		const char *dir = getenv("PS3_SPU_DIR");
		std::vector<uint8_t> z(4096);

		prog.reset(new Program(c, (std::string(dir ? dir : ".") + "/pf_spu").c_str()));
		rc.reset(new Program(c, (std::string(dir ? dir : ".") + "/rc_spu").c_str()));
		claim.reset(new Buf(c, 128));
		col.reset(new Buf(c, 384));
		ring.reset(new Buf(c, 4096));
		progress.reset(new Buf(c, 256));
		ring->write(z.data(), 4096);
	}
	~Backend()
	{
		fprintf(stderr, "card: %lu deblocking jobs %.1f ms, %lu stripe jobs %.1f ms (SPE time)\n", jobs[1],
			ticks[1] / 16666.667, jobs[0], ticks[0] / 16666.667);
		fprintf(stderr, "card: %lu inter jobs %.1f ms, %lu intra jobs %.1f ms (SPE time)\n", jobs[2],
			ticks[2] / 16666.667, jobs[3], ticks[3] / 16666.667);
	}
	Region &map(uint64_t p, size_t n, unsigned int el)
	{
		auto &r = regions[(uintptr_t)p];

		if (!r || r->size != n || r->el != el)
			r.reset(), r.reset(new Region(c, (void *)(uintptr_t)p, n, el));
		r->up();
		return *r;
	}
	/* a picture plane, rows as dav1d allocates them */
	Region &plane(uint64_t p, int pl, int stride, int h)
	{
		return map(p, (size_t)stride * (((h + 127) & ~127) >> !!pl), 1);
	}
	/* a job by a thread of its own: the ring's entry, the end behind it */
	void launch(Program &p, uint32_t job)
	{
		const uint32_t ent[4] = { 0, job, 0, 0 }, idx[32] = { 0, 2 };

		ring->poke(SPE_RING_OFF, ent, 4);
		ring->poke(0, idx, 32);
		Spe s(p, ring->ea);
		const struct spurs_stop st = s.wait();

		if (st.reason != SP3_STOP_APP_EXIT)
			throw std::runtime_error("program stopped: reason " + std::to_string(st.reason) + " npc " +
						 std::to_string(st.npc));
	}
	/* the frame with its pictures on the card; the current one's planes in out */
	uint32_t frame(Pack &p, uint32_t ea, const struct ir_frame *f, std::vector<Region *> &out)
	{
		struct ir_frame k = *f;

		/* the jobs run one by one: earlier frames are done */
		for (auto &r : k.ref)
			r.done = 0;
		for (int i = 0; i < 3; i++) {
			out.push_back(&plane(k.cur[i], i, k.stride[!!i], k.h));
			k.cur[i] = out.back()->ea();
			for (auto &r : k.ref)
				if (r.data[i])
					r.data[i] = plane(r.data[i], i, r.stride[!!i], r.h).ea();
		}
		sw_frame(k);
		return ea + p.add(&k, sizeof(k), 1, 128);
	}
	uint32_t masks() { return map((uintptr_t)&dav1d_masks, sizeof(dav1d_masks), 1).ea(); }
	/* a row's pack: a host buffer of the largest one seen so far */
	uint32_t row(size_t n)
	{
		if (!rows || rows->size < n)
			rows.reset(), rows.reset(new Buf(c, n * 3 / 2));
		return rows->ea;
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
	const int ns = (j->h + 71) >> 6, map_rows = (j->h + 63) >> 6;
	const bool db = j->type == PF_JOB_DEBLOCK;
	std::vector<Region *> out;
	std::unique_ptr<Buf> lr[3], lut;

	for (int p = 0; p < 3; p++) {
		Region &r = b.plane(j->pic[p], p, j->stride[!!p], j->h);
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
	k.done = 0;

	sw(k.type), sw(k.need), sw(k.progress), sw(k.progress2), sw(k.need2);
	swa(k.pic), swa(k.lpf), sw(k.cdef_map), swa(k.lr);
	sw32(k.stride, k.lf_level);
	swa(k.lf_level), sw(k.lf_mask), sw(k.lf_lut);
	sw32(&k.lf_sby, &k.done);
	sw(k.status);

	Buf jb(b.c, sizeof(k));

	jb.write(&k, sizeof(k));
	b.launch(*b.prog, jb.ea);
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

static size_t bound_ir(const struct ir_cmd *c, int n)
{
	size_t s = 4096 + sizeof(struct ir_frame) + n * (sizeof(*c) + 4);

	for (int i = 0; i < n; i++)
		s += c[i].cf_len + c[i].cbi_len + 32;
	return s;
}

static size_t bound_ip(const struct ip_cmd *c, int n)
{
	size_t s = 4096 + sizeof(struct ir_frame) + n * sizeof(*c);

	for (int i = 0; i < n; i++)
		s += c[i].cf_len + c[i].cbi_len + 32 + (c[i].pal ? 64 * 64 / 2 + 32 * 32 / 2 + 64 : 0);
	return s;
}

/* the status and ticks words at off of the job at at */
static void result(Backend &b, int kind, uint32_t at, size_t off, int32_t *status, uint32_t *ticks, unsigned int n)
{
	uint32_t l[64], r[8];

	b.rows->read(l, sizeof(l), at);
	memcpy(r, l + off / 4, sizeof(r));
	swa(r);
	if (r[0])
		throw std::runtime_error("rc_spu job status " + std::to_string(r[0]));
	*status = 0;
	memcpy(ticks, r + 1, 4 * n);
	b.jobs[kind]++;
	b.ticks[kind] += r[1];
}

static void run_ir(Backend &b, struct ir_job *j)
{
	const struct ir_cmd *cmds = (const struct ir_cmd *)(uintptr_t)j->cmds;
	const uint32_t *chunks = (const uint32_t *)(uintptr_t)j->chunks;
	struct ir_claim *cl = (struct ir_claim *)(uintptr_t)j->claim;
	struct ir_job k = *j;
	std::vector<Region *> out;
	const uint32_t zero[32] = {};
	Pack p;

	if (cl->next >= (uint32_t)j->n_chunks) {	/* an earlier job took the row */
		j->status = 0;
		return;
	}
	const int n = chunks[j->n_chunks];
	const uint32_t ea = b.row(bound_ir(cmds, n)), masks = b.masks();

	k.cmds = ea + pack_ir(p, cmds, n, ea, masks);
	k.chunks = ea + p.add(chunks, 4 * (j->n_chunks + 1), 4);
	p.d.resize(p.d.size() + 32);
	k.frame = b.frame(p, ea, (const struct ir_frame *)(uintptr_t)j->frame, out);
	k.claim = b.claim->ea;
	sw(k.frame), sw(k.cmds), sw(k.chunks), sw(k.claim), sw(k.n_chunks), sw(k.sb128), sw(k.status);
	const uint32_t at = p.add(&k, sizeof(k), 1, 128);

	b.rows->write(p.d.data(), p.d.size());
	b.claim->poke(0, zero, 32);
	b.launch(*b.rc, ea + at);
	result(b, 2, at, offsetof(struct ir_job, status), &j->status, j->ticks, 5);

	const uint32_t c[2] = { b.claim->peek(0), b.claim->peek(4) };

	if (c[0] != (uint32_t)j->n_chunks || c[1] != (uint32_t)j->n_chunks)
		throw std::runtime_error("claim line " + std::to_string(c[0]) + " " + std::to_string(c[1]) + " of " +
					 std::to_string(j->n_chunks));
	cl->next = cl->done = j->n_chunks;
	for (Region *r : out)
		r->down();
	for (auto &x : p.clear)
		memset(x.first, 0, x.second);
}

static void run_ip(Backend &b, struct ip_job *j)
{
	const struct ip_cmd *cmds = (const struct ip_cmd *)(uintptr_t)j->cmds;
	struct ip_job k = *j;
	std::vector<Region *> out;
	Pack p;
	const uint32_t ea = b.row(bound_ip(cmds, j->n)), masks = b.masks();
	const uint32_t done[32] = { 0, (uint32_t)j->n_chunks };
	uint32_t *host[3] = { (uint32_t *)(uintptr_t)j->progress, (uint32_t *)(uintptr_t)j->col,
			      (uint32_t *)(uintptr_t)j->col_above };

	k.cmds = ea + pack_ip(p, cmds, j->n, ea, masks);
	k.frame = b.frame(p, ea, (const struct ir_frame *)(uintptr_t)j->frame, out);
	for (int i = 0; i < 3; i++) {
		/* the rows' edges up to this one */
		out.push_back(&b.map(j->ipred_edge[i], (size_t)j->sb128w * 128 * (((const struct ir_frame *)
				     (uintptr_t)j->frame)->h / (64 << j->sb128) + 1), 1));
		k.ipred_edge[i] = out.back()->ea();
	}
	b.claim->poke(0, done, 32);
	for (int i = 0; i < 3; i++) {
		uint32_t l[32] = {};

		l[0] = *host[i];
		b.col->poke(128 * i, l, 32);
	}
	k.claim = b.claim->ea;
	k.progress = b.col->ea;
	k.col = b.col->ea + 128;
	k.col_above = b.col->ea + 256;
	sw(k.frame), sw(k.cmds), swa(k.ipred_edge), sw(k.claim), sw(k.progress), sw(k.col), sw(k.col_above);
	sw32(&k.n, &k.seq);
	sw(k.status);
	const uint32_t at = p.add(&k, sizeof(k), 1, 128);

	b.rows->write(p.d.data(), p.d.size());
	b.launch(*b.rc, (ea + at) | 1);	/* an intra job */
	result(b, 3, at, offsetof(struct ip_job, status), &j->status, j->ticks, 3);
	for (int i = 0; i < 2; i++)
		*host[i] = b.col->peek(128 * i);
	if (*host[0] != (uint32_t)j->sby + 1)
		throw std::runtime_error("progress line " + std::to_string(*host[0]) + " after row " +
					 std::to_string(j->sby));
	for (Region *r : out)
		r->down();
	for (auto &x : p.clear)
		memset(x.first, 0, x.second);
}

template <class J> static void guarded(void (*f)(Backend &, J *), J *j)
{
	std::lock_guard<std::mutex> g(lock);

	try {
		f(be(), j);
	} catch (const std::exception &e) {
		fprintf(stderr, "card: %s\n", e.what());
		_exit(3);
	}
}

extern "C" void __wrap_dav1d_spu_pf_host_job(struct pf_spe_job *j) { guarded(run, j); }
extern "C" void __wrap_dav1d_spu_ir_host_job(struct ir_job *j) { guarded(run_ir, j); }
extern "C" void __wrap_dav1d_spu_ip_host_job(struct ip_job *j) { guarded(run_ip, j); }
