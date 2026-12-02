// SPDX-License-Identifier: GPL-2.0
/*
 * AV1 decoding on the SpursEngine's SPEs: the backend of dav1d's
 * src/spe/spe_card.h. The pictures stay in card memory as references, a
 * superblock row's jobs go up in one transfer each for reconstruction and
 * filters, the SPEs take them from job rings and wait for each other through
 * progress lines; the host polls the jobs' status words.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <algorithm>
#include <map>
#include <memory>
#include <unordered_map>
#include "av1pack.hpp"
extern "C" {
#include "src/lf_mask.h"
#include "src/spe/pf_spe.h"
#include "src/spe/spe_card.h"
#include "src/spe/spe_ring.h"
extern const char card_pf_spu[], card_pf_spu_end[], card_rc_spu[], card_rc_spu_end[];
}

enum { PROG_PF, PROG_IR, PROG_IP };

struct Picture {
	uint8_t *ptr[3];
	size_t stride[3], rows[3], off[3];
	int h;
	std::unique_ptr<Buf> buf;
	bool valid = false;		/* the card has the pixels */
	uint64_t used = 0;

	Picture(Card &c, const uint64_t data[3], const int32_t st[2], int height) : h(height)
	{
		size_t n = 0;

		for (int p = 0; p < 3; p++) {
			ptr[p] = (uint8_t *)(uintptr_t)data[p];
			stride[p] = st[!!p];
			rows[p] = ((h + 127) & ~127) >> !!p;
			off[p] = n;
			n += (stride[p] * rows[p] + 127) & ~(size_t)127;
		}
		buf.reset(new Buf(c, n));
	}
	bool matches(const uint64_t data[3], const int32_t st[2], int height) const
	{
		return h == height && stride[0] == (size_t)st[0] && stride[1] == (size_t)st[1] &&
		       ptr[1] == (uint8_t *)(uintptr_t)data[1] && ptr[2] == (uint8_t *)(uintptr_t)data[2];
	}
	void copy(bool up)
	{
		for (int p = 0; p < 3; p++) {
			const size_t n = stride[p] * ((h + !!p) >> !!p);

			if (up)
				buf->write(ptr[p], n, off[p]);
			else
				buf->read(ptr[p], n, off[p]);
		}
		valid = true;
	}
};

/* memory for the rows' uploads, kept until the jobs using it are done */
struct Arena {
	std::vector<std::unique_ptr<Buf>> bufs;
	size_t cur = 0, at = 0;

	void reset() { cur = at = 0; }
	/* room for n bytes at 128: the buffer and its offset */
	std::pair<Buf *, uint32_t> room(Card &c, size_t n)
	{
		while (cur < bufs.size() && at + n > bufs[cur]->size)
			cur++, at = 0;
		if (cur == bufs.size())
			bufs.emplace_back(new Buf(c, std::max<size_t>(n * 5 / 4, 1 << 20)));
		return { bufs[cur].get(), (uint32_t)at };
	}
	void take(size_t n) { at += (n + 127) & ~(size_t)127; }
};

struct Where {
	Buf *buf;
	uint32_t off;		/* of the job's status word, its ticks behind it */
	unsigned int ticks;
};

class Av1Card {
	enum { RING_SZ = sizeof(struct spe_ring) };
	struct Ring {
		uint32_t off, write;
	};
	Card c;
	std::unique_ptr<Program> pf, rc;
	std::unique_ptr<Buf> lines, masks, edge, lpf;	/* the lines: rings, progress, claims; never freed in use */
	Ring ring[2] = {};
	std::vector<std::unique_ptr<Spe>> spes;
	std::map<uintptr_t, std::unique_ptr<Picture>> pics;
	std::map<uint64_t, unsigned int> claims;	/* host claim line -> slot */
	std::vector<Arena> slot;
	Arena filter;
	std::unordered_map<volatile int32_t *, Where> where;
	std::vector<std::pair<int, void *>> batch;
	struct spe_card_frame f = {};
	struct ir_frame frame;
	Picture *cur = nullptr;
	uint64_t frames = 0;
	double t_pack = 0, t_up = 0, t_wait = 0, t_down = 0;
	uint64_t bytes_up = 0, polls = 0;

	enum { LINES = 128, MAX_SLOTS = 16 };
	uint32_t at_progress() const { return 2 * RING_SZ; }
	uint32_t at_claim(unsigned int s) const { return at_progress() + LINES * (2 + MAX_SLOTS + s); }

	uint32_t line(uint64_t host) const
	{
		const uint64_t col = (uintptr_t)f.col_progress;

		if (host == (uintptr_t)f.progress)
			return lines->ea + at_progress();
		if (host == (uintptr_t)f.ip_progress)
			return lines->ea + at_progress() + LINES;
		if (host < col || host >= col + LINES * f.slots)
			throw std::runtime_error("unknown progress line");
		return lines->ea + at_progress() + LINES * 2 + (host - col);
	}
	unsigned int slot_of(uint64_t claim)
	{
		const auto i = claims.emplace(claim, claims.size()).first;

		if (i->second >= MAX_SLOTS)
			throw std::runtime_error("too many rows in flight");
		return i->second;
	}
	Picture &picture(const uint64_t data[3], const int32_t stride[2], int h)
	{
		auto &p = pics[data[0]];

		if (!p || !p->matches(data, stride, h))
			p.reset(), p.reset(new Picture(c, data, stride, h));
		p->used = frames;
		return *p;
	}
	/* pictures not used lately: the host's allocator went on to other addresses */
	void drop_old()
	{
		for (auto i = pics.begin(); i != pics.end();)
			if (i->second && i->second->used + 64 < frames)
				i = pics.erase(i);
			else
				++i;
	}
	void push(Ring &r, const std::vector<uint64_t> &jobs)
	{
		for (size_t i = 0; i < jobs.size();) {
			const uint32_t k = (r.write + i) % SPE_RING;
			const size_t n = std::min({ jobs.size() - i, (size_t)SPE_RING - k, (size_t)60 });
			std::vector<uint32_t> e;

			for (size_t j = i; j < i + n; j++)
				e.push_back(jobs[j] >> 32), e.push_back((uint32_t)jobs[j]);
			lines->poke(r.off + offsetof(struct spe_ring, ea) + 8 * k, e.data(), e.size());
			i += n;
		}
		r.write += jobs.size();
		lines->poke(r.off + offsetof(struct spe_ring, write), &r.write, 1);
	}
	void upload(Arena &a, const std::pair<Buf *, uint32_t> &r, size_t bound, Pack &p)
	{
		if (p.d.size() > bound)
			throw std::runtime_error("row larger than its bound");
		const double t = now_s();

		r.first->write(p.d.data(), p.d.size(), r.second);
		a.take(p.d.size());
		t_up += now_s() - t;
		bytes_up += p.d.size();
	}
	template <class T> static size_t bound_cmds(const T *v, int n)
	{
		size_t s = (sizeof(T) + 32) * n;

		for (int i = 0; i < n; i++)
			s += v[i].cf_len + v[i].cbi_len;
		return s;
	}

	void flush_rc()
	{
		std::vector<struct ir_job *> ir;
		struct ip_job *ip = nullptr;

		for (auto &b : batch)
			if (b.first == PROG_IR)
				ir.push_back((struct ir_job *)b.second);
			else if (b.first == PROG_IP)
				ip = (struct ip_job *)b.second;
		if (!ip)
			throw std::runtime_error("a row without intra job");

		const double t0 = now_s(), up0 = t_up;
		const unsigned int s = slot_of(ip->claim);
		const struct ir_cmd *ic = ir.empty() ? nullptr : (const struct ir_cmd *)(uintptr_t)ir[0]->cmds;
		const uint32_t *ch = ir.empty() ? nullptr : (const uint32_t *)(uintptr_t)ir[0]->chunks;
		const struct ip_cmd *pc = (const struct ip_cmd *)(uintptr_t)ip->cmds;
		const int n = ic ? ch[ir[0]->n_chunks] : 0;
		size_t bound = 4096 + sizeof(frame) + (n ? bound_cmds(ic, n) + 4 * (ir[0]->n_chunks + 1) : 0) +
			       bound_cmds(pc, ip->n) + sizeof(struct ir_job) * ir.size() + sizeof(struct ip_job);

		for (int i = 0; i < ip->n; i++)
			bound += pc[i].pal ? 64 * 64 / 2 + 32 * 32 / 2 + 64 : 0;
		if (slot.size() <= s)
			slot.resize(s + 1);
		slot[s].reset();		/* dav1d waited for the slot's previous row */

		const auto r = slot[s].room(c, bound);
		const uint32_t ea = r.first->ea + r.second, claim = lines->ea + at_claim(s), zero[32] = {};
		std::vector<uint64_t> jobs;
		Pack p;

		lines->poke(at_claim(s), zero, 32);
		const uint32_t fr = ea + p.add(&frame, sizeof(frame), 1, 128);

		if (n) {
			const uint32_t cmds = ea + pack_ir(p, ic, n, ea, masks->ea);
			const uint32_t chunks = ea + p.add(ch, 4 * (ir[0]->n_chunks + 1), 4);

			p.d.resize(p.d.size() + 32);
			for (auto *j : ir) {
				struct ir_job k = *j;

				k.frame = fr, k.cmds = cmds, k.chunks = chunks, k.claim = claim;
				sw(k.frame), sw(k.cmds), sw(k.chunks), sw(k.claim), sw(k.n_chunks), sw(k.sb128), sw(k.status);
				const uint32_t at = p.add(&k, sizeof(k), 1, 128);

				jobs.push_back(ea + at);
				where[&j->status] = { r.first, (uint32_t)(r.second + at + offsetof(struct ir_job, status)), 4 };
			}
		}
		struct ip_job k = *ip;

		k.frame = fr;
		k.cmds = ea + pack_ip(p, pc, ip->n, ea, masks->ea);
		for (int i = 0; i < 3; i++)
			k.ipred_edge[i] = edge->ea + i * f.ipred_edge_sz;
		k.claim = claim;
		k.progress = line(k.progress), k.col = line(k.col), k.col_above = line(k.col_above);
		sw(k.frame), sw(k.cmds), swa(k.ipred_edge), sw(k.claim), sw(k.progress), sw(k.col), sw(k.col_above);
		sw32(&k.n, k.pad);
		sw(k.status);
		const uint32_t at = p.add(&k, sizeof(k), 1, 128);

		jobs.push_back((ea + at) | 1);
		where[&ip->status] = { r.first, (uint32_t)(r.second + at + offsetof(struct ip_job, status)), 3 };
		upload(slot[s], r, bound, p);
		/* as the SPEs leave them on a PS3, for the next frame's entropy pass */
		for (auto &x : p.clear)
			memset(x.first, 0, x.second);
		push(ring[1], jobs);
		t_pack += now_s() - t0 - (t_up - up0);
	}

	static int map_row0(const struct pf_spe_job *j) { return j->y0 >> 6; }
	static int map_rows(const struct pf_spe_job *j)
	{
		const int end = j->y1 >= j->h ? (j->bh * 4 + 7) & ~7 : j->y1;

		return ((end - 1) >> 6) - map_row0(j) + 1;
	}
	static size_t bound_pf(const struct pf_spe_job *j)
	{
		if (j->type == PF_JOB_DEBLOCK)
			return 4096 + sizeof(*j) + sizeof(Av1FilterLUT) + sizeof(Av1Filter) * j->lf_sb128w +
			       (size_t)(34 + 18) * 2 * j->lf_b4_stride;
		return 4096 + sizeof(*j) + sizeof(struct pf_cdef_blk) * j->sb64w * map_rows(j) +
		       sizeof(struct pf_lr_unit) * (j->lr_n[0] + j->lr_n[1] + j->lr_n[2]);
	}
	void pack_deblock(Pack &p, const struct pf_spe_job *j, struct pf_spe_job &k, uint32_t ea)
	{
		const int sbsz = 32 >> !j->lf_sb128, top = j->lf_sby > 0, b4s = j->lf_b4_stride;
		const int n = std::min(j->lf_h4 - j->lf_sby * sbsz, sbsz);
		Av1FilterLUT u = *(const Av1FilterLUT *)(uintptr_t)j->lf_lut;

		for (int i = 0; i < 2; i++)
			k.lf_level[i] = ea + top * 2 * b4s +
				p.add((const uint8_t *)(uintptr_t)j->lf_level[i] - top * 2 * b4s,
				      (size_t)(top + (i ? (n + 1) / 2 : n)) * 2 * b4s, 1);
		/* only the filter masks of Av1Filter are read, 16 bit */
		k.lf_mask = ea + p.add((const void *)(uintptr_t)j->lf_mask, sizeof(Av1Filter) * j->lf_sb128w, 2);
		swa(u.sharp);
		k.lf_lut = ea + p.add(&u, sizeof(u), 1, 128);
	}
	void pack_stripe(Pack &p, const struct pf_spe_job *j, struct pf_spe_job &k, uint32_t ea)
	{
		const size_t row = sizeof(struct pf_cdef_blk) * j->sb64w;
		const int r0 = map_row0(j);

		k.cdef_map = ea + p.add((const uint8_t *)(uintptr_t)j->cdef_map + r0 * row, row * map_rows(j), 1) -
			     (uint64_t)(r0 * row);
		for (int i = 0; i < 3; i++) {
			const struct pf_lr_unit *h = (const struct pf_lr_unit *)(uintptr_t)j->lr[i];
			std::vector<struct pf_lr_unit> u(h, h + (j->lr_n[i] ? j->lr_n[i] : 0));

			for (auto &x : u) {
				sw(x.x), sw(x.w);
				if (x.fn == PF_LR_WIENER)
					swa(x.params.filter[0]), swa(x.params.filter[1]);
				else
					sw(x.params.sgr.s0), sw(x.params.sgr.s1), sw(x.params.sgr.w0), sw(x.params.sgr.w1);
			}
			k.lr[i] = u.empty() ? 0 : ea + p.add(u.data(), u.size() * sizeof(u[0]), 1);
		}
	}
	void flush_pf()
	{
		const double t0 = now_s(), up0 = t_up;
		size_t bound = 0;

		for (auto &b : batch)
			bound += bound_pf((const struct pf_spe_job *)b.second);

		const auto r = filter.room(c, bound);
		const uint32_t ea = r.first->ea + r.second;
		std::vector<uint64_t> jobs;
		Pack p;

		for (auto &b : batch) {
			struct pf_spe_job *j = (struct pf_spe_job *)b.second, k = *j;

			for (int i = 0; i < 3; i++) {
				k.pic[i] = cur->buf->ea + cur->off[i];
				k.lpf[i] = lpf->ea + (j->lpf[i] - (uintptr_t)f.lpf);
			}
			k.progress = line(j->progress);
			k.progress2 = j->progress2 ? line(j->progress2) : 0;
			if (j->type == PF_JOB_DEBLOCK)
				pack_deblock(p, j, k, ea);
			else
				pack_stripe(p, j, k, ea);
			sw(k.type), sw(k.need), sw(k.progress), sw(k.progress2), sw(k.need2);
			swa(k.pic), swa(k.lpf), sw(k.cdef_map), swa(k.lr);
			sw32(k.stride, k.lf_level);
			swa(k.lf_level), sw(k.lf_mask), sw(k.lf_lut);
			sw32(&k.lf_sby, k.pad);
			sw(k.status);
			const uint32_t at = p.add(&k, sizeof(k), 1, 128);

			jobs.push_back(ea + at);
			where[&j->status] = { r.first, (uint32_t)(r.second + at + offsetof(struct pf_spe_job, status)), 3 };
		}
		upload(filter, r, bound, p);
		push(ring[0], jobs);
		t_pack += now_s() - t0 - (t_up - up0);
	}

public:
	bool dead = false;

	Av1Card(int n, int n_pf)
	{
		const std::vector<uint8_t> z(at_claim(MAX_SLOTS));

		pf.reset(new Program(c, card_pf_spu, card_pf_spu_end - card_pf_spu));
		rc.reset(new Program(c, card_rc_spu, card_rc_spu_end - card_rc_spu));
		lines.reset(new Buf(c, z.size()));
		lines->write(z.data(), z.size());
		masks.reset(new Buf(c, sizeof(dav1d_masks)));
		masks->write(&dav1d_masks, sizeof(dav1d_masks));
		ring[1].off = RING_SZ;
		for (int i = 0; i < n; i++)
			spes.emplace_back(new Spe(i < n_pf ? *pf : *rc, lines->ea + ring[i >= n_pf].off));
		n_spe[0] = n_pf;
		n_spe[1] = n - n_pf;
	}
	~Av1Card()
	{
		try {
			/* a job address of 0 ends a thread */
			for (int i = 0; i < 2 && !dead; i++)
				push(ring[i], std::vector<uint64_t>(n_spe[i]));
			for (auto &s : spes)
				if (!dead)
					s->wait();
		} catch (const std::exception &e) {
			fprintf(stderr, "av1 card: %s\n", e.what());
		}
		if (frames)
			fprintf(stderr, "av1 card: per frame packing %.2f ms, upload %.2f ms (%.0f KB), waiting %.2f ms "
				"(%.0f polls), download %.2f ms\n", t_pack * 1e3 / frames, t_up * 1e3 / frames,
				bytes_up / 1024. / frames, t_wait * 1e3 / frames, (double)polls / frames,
				t_down * 1e3 / frames);
	}
	void frame_start(const struct spe_card_frame &n)
	{
		const uint32_t zero[120] = {};

		f = n;
		frame = *f.irf;
		frames++;
		drop_old();
		if (f.slots > MAX_SLOTS)
			throw std::runtime_error("too many rows in flight");
		cur = &picture(frame.cur, frame.stride, frame.h);
		cur->valid = false;
		for (int i = 0; i < 3; i++)
			frame.cur[i] = cur->buf->ea + cur->off[i];
		for (auto &r : frame.ref) {
			if (!f.inter || !r.data[0])
				continue;
			Picture &p = picture(r.data, r.stride, r.h);

			if (!p.valid)
				p.copy(true);
			for (int i = 0; i < 3; i++)
				r.data[i] = p.buf->ea + p.off[i];
		}
		sw_frame(frame);
		if (!edge || edge->size < 3 * f.ipred_edge_sz)
			edge.reset(), edge.reset(new Buf(c, 3 * f.ipred_edge_sz));
		if (!lpf || lpf->size < f.lpf_sz)
			lpf.reset(), lpf.reset(new Buf(c, f.lpf_sz));
		filter.reset();
		where.clear();
		/* the progress lines; the previous frame's jobs are done */
		for (uint32_t o = at_progress(), e = at_claim(0); o < e; o += sizeof(zero))
			lines->poke(o, zero, std::min<uint32_t>(sizeof(zero), e - o) / 4);
	}
	void frame_end()
	{
		const double t = now_s();

		cur->copy(false);
		t_down += now_s() - t;
	}
	void frame_host(const void *data)
	{
		const auto i = pics.find((uintptr_t)data);

		if (i != pics.end() && i->second)
			i->second->valid = false;
	}
	void submit(int prog, void *job) { batch.emplace_back(prog, job); }
	void flush()
	{
		if (batch.empty())
			return;
		if (batch[0].first == PROG_PF)
			flush_pf();
		else
			flush_rc();
		batch.clear();
	}
	void wait(volatile int32_t *status)
	{
		const auto i = where.find(status);
		const double t = now_s();
		uint32_t r[5];

		if (i == where.end())
			throw std::runtime_error("waiting for a job never submitted");
		const Where &w = i->second;

		for (;;) {
			w.buf->peek(w.off, r, 1 + w.ticks);
			polls++;
			if (r[0] != 0xffffffff)
				break;
			if (now_s() - t > 5) {
				for (auto &s : spes)
					fprintf(stderr, "av1 card: %s\n", s->describe().c_str());
				throw std::runtime_error("a job does not complete");
			}
			nap_us(100);
		}
		for (unsigned int k = 0; k < w.ticks; k++)
			((volatile uint32_t *)status)[1 + k] = r[1 + k];
		*status = r[0];
		t_wait += now_s() - t;
	}

private:
	int n_spe[2];
};

static std::unique_ptr<Av1Card> card;

/* dav1d decodes the stream on the host after an error */
template <class F> static int guarded(F f)
{
	if (!card || card->dead)
		return -1;
	try {
		f();
		return 0;
	} catch (const std::exception &e) {
		fprintf(stderr, "av1 card: %s\n", e.what());
		card->dead = true;
		return -1;
	}
}

extern "C" int dav1d_card_open(int n, int n_pf)
{
	try {
		card.reset(new Av1Card(n, n_pf));
		return 0;
	} catch (const std::exception &e) {
		fprintf(stderr, "av1 card: %s\n", e.what());
		return -1;
	}
}

extern "C" void dav1d_card_close(void) { card.reset(); }

extern "C" int dav1d_card_frame_start(const struct spe_card_frame *f)
{
	return guarded([&] { card->frame_start(*f); });
}

extern "C" int dav1d_card_frame_end(void)
{
	return guarded([] { card->frame_end(); });
}

extern "C" void dav1d_card_frame_host(const void *data)
{
	guarded([&] { card->frame_host(data); });
}

extern "C" void dav1d_card_submit(int prog, void *job)
{
	guarded([&] { card->submit(prog, job); });
}

extern "C" int dav1d_card_flush(void)
{
	return guarded([] { card->flush(); });
}

extern "C" void dav1d_card_wait(volatile int32_t *status)
{
	if (guarded([&] { card->wait(status); }))
		*status = 1;
}
