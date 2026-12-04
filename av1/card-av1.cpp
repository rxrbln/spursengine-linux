// SPDX-License-Identifier: GPL-2.0
/*
 * AV1 decoding on the SpursEngine's SPEs: the backend of dav1d's
 * src/spe/spe_card.h. The pictures stay in card memory as references, a
 * superblock row's jobs go up in one transfer each for reconstruction and
 * filters, the SPEs take them from job rings and wait for each other through
 * progress lines. The card serves about 4000 commands a second, so there are
 * few: a thread hands the rows over (an upload and a ring command for all that
 * are ready), another one polls the jobs' results, three more download the
 * filtered rows' planes in bands.
 * The SPEs write the results side by side into a ring: one read shows all that
 * are done, each job's published at once, not held up by its row's slower
 * jobs. A thread of its own clears the lines of a frame (slow commands). The
 * deblocking's levels and masks go up packed (pf_spe.h), host buffers are 128
 * byte aligned (no bounce copies).
 * Several frames may be in flight, each in its context with memory of its own.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include "av1pack.hpp"
extern "C" {
#include "src/lf_mask.h"
#include "src/spe/pf_spe.h"
#include "src/spe/spe_card.h"
#define SPE_RING_POLL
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
	void up()
	{
		for (int p = 0; p < 3; p++)
			buf->write(ptr[p], stride[p] * ((h + !!p) >> !!p), off[p]);
		valid = true;
	}
	/* a plane of the luma rows y0 .. y1 - 1; y0 a multiple of 8 */
	void rows_down(int p, int y0, int y1)
	{
		const size_t a = (y0 >> !!p) * stride[p], e = ((y1 + !!p) >> !!p) * stride[p];

		buf->read(ptr[p] + a, e - a, off[p] + a);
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

/* work in order on a thread of its own; its first error stays */
class Worker {
	std::mutex m;
	std::condition_variable more, idle;
	std::deque<std::function<void()>> q;
	bool busy = false, quit = false;
	std::string error;
	std::thread t;

	void run()
	{
		std::unique_lock<std::mutex> l(m);

		for (;;) {
			more.wait(l, [&] { return quit || !q.empty(); });
			if (q.empty())
				return;
			const auto f = std::move(q.front());

			q.pop_front();
			busy = true;
			l.unlock();
			std::string e;
			try {
				if (!failed)
					f();
			} catch (const std::exception &x) {
				e = x.what();
			}
			l.lock();
			busy = false;
			if (!e.empty())
				error = e, failed = true;
			if (q.empty() || failed)
				idle.notify_all();
		}
	}

public:
	std::atomic<bool> failed{false};

	Worker() : t([this] { run(); }) {}
	~Worker()
	{
		{
			std::lock_guard<std::mutex> l(m);
			quit = true;
		}
		more.notify_one();
		t.join();
	}
	void add(std::function<void()> f)
	{
		{
			std::lock_guard<std::mutex> l(m);
			q.push_back(std::move(f));
		}
		more.notify_one();
	}
	void check()
	{
		std::lock_guard<std::mutex> l(m);

		if (failed)
			throw std::runtime_error(error);
	}
	/* until all of it is done */
	void drain()
	{
		std::unique_lock<std::mutex> l(m);

		idle.wait(l, [&] { return failed || (q.empty() && !busy); });
		if (failed)
			throw std::runtime_error(error);
	}
};

/* a frame context's: what its jobs use besides the pictures */
struct Frame {
	std::unique_ptr<Buf> claims, edge, lpf;
	Arena arena;				/* the uploads */
	Arena scratch;				/* not uploaded: the SPEs' expanded deblocking data */
	struct spe_card_frame f = {};
	struct ir_frame frame;
	Picture *pic = nullptr;
	int pending = 0;			/* groups whose rows are not here yet */
	uint64_t clear = 0;			/* its lines' clearing */
};

/* the jobs handed over together, their results in the ring's slots */
struct Group {
	struct Job {
		volatile int32_t *status;	/* the host's copy, its ticks behind it */
		uint64_t slot;
		unsigned int ticks;
	};
	uint64_t seq = 0;			/* the upload it is in */
	std::vector<Job> jobs;
	int y0 = 0, y1 = 0;			/* the rows its stripes complete */
	Frame *frame;
	Picture *pic;
	std::atomic<int> left{0};		/* planes still to come */

	void add(volatile int32_t *status, uint64_t slot, unsigned int ticks) { jobs.push_back({ status, slot, ticks }); }
};

/* a row's upload and its jobs */
struct Upload {
	Buf *buf;
	uint32_t at;
	Bytes d;
	std::vector<uint32_t> jobs[2];
	uint64_t clear;				/* the lines' clearing it waits for */
};

class Av1Card {
	/* downloads of at least 256 KB of luma rows: larger ones delay the uploads */
	enum { LINE = 128, POLL_US = 500, DOWN_MIN = 256 * 1024 };
	/* result slots: status, ticks; free again once published */
	enum { RES = 32, RES_N = 8192 };
	/* the jobs appended, those known to be taken */
	struct Ring {
		uint32_t write, read;
	};
	Card c;
	std::unique_ptr<Program> pf, rc;
	/* lock lines (rings and progress, claims): never freed while the SPEs run */
	std::unique_ptr<Buf> lines;
	const uint8_t *host_lines;
	size_t lines_sz;
	std::vector<std::unique_ptr<Buf>> old_claims;
	std::unique_ptr<Buf> masks, results;
	Bytes res_host;				/* the ring as last read */
	/* a slot's job: its host status, set as soon as a read shows it done */
	struct Slot {
		volatile int32_t *status;
		unsigned int ticks;
		bool pub;
	};
	std::vector<Slot> slots;
	/* slots handed out, filled in, those below all published */
	uint64_t res_next = 0, res_filled = 0, res_pub = 0, res_free = 0;
	Ring ring[2] = {};
	uint32_t ent[2][SPE_POLL_RING] = {};
	int n_spe[2];
	std::vector<std::unique_ptr<Spe>> spes;
	std::map<uintptr_t, std::unique_ptr<Picture>> pics;
	std::vector<std::pair<int, void *>> batch;
	std::vector<std::unique_ptr<Frame>> frame;
	Frame *cur = nullptr;			/* the one being submitted */
	std::mutex m;
	std::condition_variable uploaded, finished;
	std::deque<Upload> up;			/* not handed over yet */
	std::deque<std::shared_ptr<Group>> rows[3];	/* filtered, a plane's not downloaded yet */
	uint64_t n_handed = 0, n_uploaded = 0, frames = 0, bytes_up = 0;
	double t_pack = 0, t_up = 0, t_wait = 0, t_fwait = 0, t_down[3] = {};
	std::unique_ptr<Worker> submitter, finisher, down[3], clearer;
	uint64_t n_clear = 0, n_cleared = 0;
	std::condition_variable cleared;

	enum { AT_LINES = sizeof(struct spe_poll_rings) };

	uint32_t line(uint64_t host) const
	{
		const uint64_t off = host - (uintptr_t)host_lines;

		if (off >= lines_sz)
			throw std::runtime_error("unknown progress line");
		return lines->ea + AT_LINES + off;
	}
	static void clear(Buf &b, uint32_t off, uint32_t end)
	{
		const uint32_t zero[120] = {};

		for (; off < end; off += sizeof(zero))
			b.poke(off, zero, std::min<uint32_t>(sizeof(zero), end - off) / 4);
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
	/* the jobs to the rings in one command, both rings' entries being next to each other */
	void push(const std::vector<uint32_t> (&jobs)[2])
	{
		uint32_t lo = 2 * SPE_POLL_RING, hi = 0;

		for (int i = 0; i < 2; i++)
			for (const uint32_t j : jobs[i]) {
				Ring &r = ring[i];

				/* not over entries still to be taken */
				for (const double t = now_s(); r.write - r.read >= SPE_POLL_RING; nap_us(100)) {
					if (hi)
						flush_entries(lo, hi), lo = 2 * SPE_POLL_RING, hi = 0;
					r.read = lines->peek(LINE * i);
					if (now_s() - t > 5)
						throw std::runtime_error("the job ring stays full");
				}
				const uint32_t k = r.write % SPE_POLL_RING, at = i * SPE_POLL_RING + k;

				ent[i][k] = spe_poll_entry(j, r.write++);
				lo = std::min(lo, at);
				hi = std::max(hi, at + 1);
			}
		if (hi)
			flush_entries(lo, hi);
	}
	void flush_entries(uint32_t lo, uint32_t hi)
	{
		lines->poke(offsetof(struct spe_poll_rings, ent) + 4 * lo, &ent[0][0] + lo, hi - lo);
	}

	template <class T> static size_t bound_cmds(const T *v, int n)
	{
		size_t s = (sizeof(T) + 32) * n;

		for (int i = 0; i < n; i++)
			s += Pack::coefs_bound(v[i].cf_len) + v[i].cbi_len;
		return s;
	}
	static size_t bound_rc(const struct ir_job *ir, const struct ip_job *ip)
	{
		const struct ip_cmd *pc = (const struct ip_cmd *)(uintptr_t)ip->cmds;
		size_t n = 4096 + sizeof(struct ir_frame) + bound_cmds(pc, ip->n) + sizeof(*ip);

		for (int i = 0; i < ip->n; i++)
			n += pc[i].pal ? 64 * 64 / 2 + 32 * 32 / 2 + 64 : 0;
		if (ir)
			n += bound_cmds((const struct ir_cmd *)(uintptr_t)ir->cmds,
					((const uint32_t *)(uintptr_t)ir->chunks)[ir->n_chunks]) + 4 * (ir->n_chunks + 1);
		return n;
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
			return 4096 + sizeof(*j) + sizeof(Av1FilterLUT) + (16 * PF_LF_MASK_QW + 16) * j->lf_sb128w +
			       (size_t)(34 + 18) * (2 * j->lf_b4_stride + 16 * (j->lf_b4_stride / (8 * PF_LF_CHUNK) + 1));
		return 4096 + sizeof(*j) + sizeof(struct pf_cdef_blk) * j->sb64w * map_rows(j) +
		       sizeof(struct pf_lr_unit) * (j->lr_n[0] + j->lr_n[1] + j->lr_n[2]);
	}

	/* a row's reconstruction jobs, big-endian; the pack will be at ea */
	void pack_rc(Pack &p, uint32_t ea, const std::vector<struct ir_job *> &ir, const struct ip_job *ip,
		     std::vector<struct ir_job> &kr, struct ip_job &k)
	{
		const uint32_t claim = cur->claims->ea + LINE * ip->sby;
		const uint32_t fr = ea + p.add(&cur->frame, sizeof(cur->frame), 1, 128);

		if (!ir.empty()) {
			const uint32_t *ch = (const uint32_t *)(uintptr_t)ir[0]->chunks;
			const struct ir_cmd *ic = (const struct ir_cmd *)(uintptr_t)ir[0]->cmds;
			const uint32_t cmds = ea + pack_ir(p, ic, ch[ir[0]->n_chunks], ea, masks->ea);
			const uint32_t chunks = ea + p.add(ch, 4 * (ir[0]->n_chunks + 1), 4);

			p.d.resize(p.d.size() + 32);
			for (auto *j : ir) {
				kr.push_back(*j);
				struct ir_job &q = kr.back();

				q.frame = fr, q.cmds = cmds, q.chunks = chunks, q.claim = claim;
				sw(q.frame), sw(q.cmds), sw(q.chunks), sw(q.claim), sw(q.n_chunks), sw(q.sb128), sw(q.status);
			}
		}
		k = *ip;
		k.frame = fr;
		k.cmds = ea + pack_ip(p, (const struct ip_cmd *)(uintptr_t)ip->cmds, ip->n, ea, masks->ea);
		for (int i = 0; i < 3; i++)
			k.ipred_edge[i] = cur->edge->ea + i * cur->f.ipred_edge_sz;
		k.claim = claim;
		k.progress = line(k.progress), k.col = line(k.col), k.col_above = line(k.col_above);
		sw(k.frame), sw(k.cmds), swa(k.ipred_edge), sw(k.claim), sw(k.progress), sw(k.col), sw(k.col_above);
		sw32(&k.n, &k.seq);
		sw(k.status);
	}
	/* rows of wq used quadwords stride bytes apart, packed as pf_spe.h has it */
	static void pack_rows(Pack &p, const uint8_t *s, size_t rows, int wq, size_t stride, bool above)
	{
		for (int c0 = 0; c0 < wq; c0 += PF_LF_CHUNK) {
			const int cw = std::min(PF_LF_CHUNK, wq - c0);

			for (size_t y = 0; y < rows; y++) {
				const uint8_t *const q = s + y * stride + 16 * c0;
				const size_t h = p.d.size();
				uint8_t map[16] = {};

				p.d.resize(h + 16);
				for (int i = 0; i < cw; i++) {
					const uint8_t *const v = q + 16 * i;
					uint64_t z[2];

					memcpy(z, v, 16);
					if (above && y ? !memcmp(v, v - stride, 16) : !(z[0] | z[1]))
						continue;
					map[i / 8] |= 0x80 >> (i % 8);
					p.d.insert(p.d.end(), v, v + 16);
				}
				memcpy(&p.d[h], map, 16);
			}
		}
	}
	/* the row's Av1Filter masks, big-endian, PF_LF_MASK_STRIDE apart; a 64 row's
	 * without the other half */
	static Bytes lf_masks(const struct pf_spe_job *j)
	{
		Bytes m((size_t)PF_LF_MASK_STRIDE * j->lf_sb128w);
		const int h = j->lf_sb128 ? -1 : j->lf_sby & 1;

		for (int c = 0; c < j->lf_sb128w; c++) {
			Av1Filter f = ((const Av1Filter *)(uintptr_t)j->lf_mask)[c];

			for (int y = 0; h >= 0 && y < 32; y++) {
				for (int s = 0; s < 3; s++) {
					f.filter_y[0][y][s][!h] = 0;
					if ((y >= 16) != h)
						f.filter_y[1][y][s][0] = f.filter_y[1][y][s][1] = 0;
				}
				for (int s = 0; s < 2; s++) {
					f.filter_uv[0][y][s][!h] = 0;
					if ((y >= 8) != h)
						f.filter_uv[1][y][s][0] = f.filter_uv[1][y][s][1] = 0;
				}
			}
			swap_copy(&m[(size_t)PF_LF_MASK_STRIDE * c], (const uint8_t *)&f, 16 * PF_LF_MASK_QW, 2);
		}
		return m;
	}
	void pack_deblock(Pack &p, const struct pf_spe_job *j, struct pf_spe_job &k, uint32_t ea)
	{
		const int sbsz = 32 >> !j->lf_sb128, top = j->lf_sby > 0, b4s = j->lf_b4_stride;
		const int n = std::min(j->lf_h4 - j->lf_sby * sbsz, sbsz);
		Av1FilterLUT u = *(const Av1FilterLUT *)(uintptr_t)j->lf_lut;

		const size_t st = 2 * b4s, rows[2] = { (size_t)(top + n), (size_t)(top + (n + 1) / 2) };
		const int wq[2] = { (2 * j->lf_w4 + 15) >> 4, (2 * ((j->lf_w4 + 1) >> 1) + 15) >> 4 };
		const size_t lsz[2] = { rows[0] * st, rows[1] * st }, msz = (size_t)PF_LF_MASK_STRIDE * j->lf_sb128w;
		const auto r = cur->scratch.room(c, lsz[0] + lsz[1] + msz + 256);
		const uint32_t dst = r.first->ea + r.second;
		const size_t h = (p.d.size() + 15) & ~(size_t)15;

		/* packed (pf_spe.h), expanded by the SPU to card memory of the frame's */
		cur->scratch.take(lsz[0] + lsz[1] + msz + 256);
		p.d.resize(h + 16);
		for (int i = 0; i < 2; i++) {
			pack_rows(p, (const uint8_t *)(uintptr_t)j->lf_level[i] - top * st, rows[i], wq[i], st, true);
			k.lf_level[i] = dst + (i ? (lsz[0] + 127) & ~(size_t)127 : 0) + top * st;
		}
		k.lf_mask = dst + ((lsz[0] + 127) & ~(size_t)127) + ((lsz[1] + 127) & ~(size_t)127);
		pack_rows(p, lf_masks(j).data(), j->lf_sb128w, PF_LF_MASK_QW, PF_LF_MASK_STRIDE, false);
		spurs_put_be32(&p.d[h], p.d.size() - h);
		k.lf_packed = ea + h;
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
			std::vector<struct pf_lr_unit> u(h, h + j->lr_n[i]);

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
	struct pf_spe_job pack_pf(Pack &p, const struct pf_spe_job *j, uint32_t ea)
	{
		struct pf_spe_job k = *j;

		for (int i = 0; i < 3; i++) {
			k.pic[i] = cur->pic->buf->ea + cur->pic->off[i];
			k.lpf[i] = cur->lpf->ea + (j->lpf[i] - (uintptr_t)cur->f.lpf);
		}
		k.progress = line(j->progress);
		k.progress2 = j->progress2 ? line(j->progress2) : 0;
		k.done = j->done ? line(j->done) : 0;
		if (j->type == PF_JOB_DEBLOCK)
			pack_deblock(p, j, k, ea);
		else
			pack_stripe(p, j, k, ea);
		sw(k.type), sw(k.need), sw(k.progress), sw(k.progress2), sw(k.need2);
		swa(k.pic), swa(k.lpf), sw(k.cdef_map), swa(k.lr);
		sw32(k.stride, k.lf_level);
		swa(k.lf_level), sw(k.lf_mask), sw(k.lf_lut);
		sw32(&k.lf_sby, &k.done);
		sw(k.done), sw(k.lf_packed);
		sw(k.status);
		return k;
	}

	/* a slot's status when done: never 0, differs from the slot's previous ones */
	static uint32_t res_tag(uint64_t s) { return 0x10000 + (s & 0x3fffffff); }
	uint32_t res_ea(uint64_t s) const { return results->ea + RES * (s % RES_N); }
	const uint8_t *res(uint64_t s) const { return &res_host[RES * (s % RES_N)]; }
	bool res_done(uint64_t s) const { return spurs_be32(res(s)) == res_tag(s); }
	template <class J> void to_slot(J &k, uint64_t s) const
	{
		k.result = res_ea(s), k.seq = res_tag(s);
		sw(k.result), sw(k.seq);
	}
	/* the ring from slot s to the last one handed out (or the ring's end), one transfer */
	void res_read(uint64_t s)
	{
		uint64_t e;

		{
			std::lock_guard<std::mutex> l(m);
			e = res_next;
		}
		const uint32_t a = RES * (s % RES_N) & ~(LINE - 1);
		const uint32_t b = std::min<uint64_t>(RES * (s % RES_N + (e - s)), RES * RES_N);

		results->read(&res_host[a], ((b + LINE - 1) & ~(LINE - 1)) - a, a);
	}
	/* until the group's jobs are done (their statuses published) */
	void finish(Group &g)
	{
		const double t = now_s();

		/* not polled before its upload */
		{
			std::unique_lock<std::mutex> l(m);

			while (n_uploaded < g.seq) {
				uploaded.wait_for(l, std::chrono::milliseconds(50));
				submitter->check();
			}
		}
		const auto pub = [&] {
			return std::all_of(g.jobs.begin(), g.jobs.end(),
					   [&](const Group::Job &j) { return slots[j.slot % RES_N].pub; });
		};
		for (;;) {
			publish();
			if (pub())
				break;
			res_read(res_pub);
			publish();
			if (pub())
				break;
			if (now_s() - t > 5) {
				for (auto &s : spes)
					fprintf(stderr, "av1 card: %s\n", s->describe().c_str());
				throw std::runtime_error("jobs do not complete");
			}
			nap_us(POLL_US);
		}
	}
	/* every job the ring shows done to the host's copies, the status word last: not held
	 * up by the slower jobs of its group */
	void publish()
	{
		uint64_t e;
		bool any = false;

		{
			std::lock_guard<std::mutex> l(m);
			e = res_filled;
		}
		for (uint64_t s = res_pub; s < e; s++) {
			Slot &x = slots[s % RES_N];

			if (x.pub || !res_done(s))
				continue;
			for (unsigned int k = 1; k <= x.ticks; k++)
				((volatile uint32_t *)x.status)[k] = spurs_be32(res(s) + 4 * k);
			__atomic_store_n(x.status, 0, __ATOMIC_RELEASE);
			x.pub = any = true;
		}
		while (res_pub < e && slots[res_pub % RES_N].pub)
			res_pub++;
		if (any) {
			std::lock_guard<std::mutex> l(m);
			res_free = res_pub;
			finished.notify_all();
		}
	}
	/* the row seq and those behind it that are ready, side by side in card memory, in one
	 * transfer; not if an earlier row's took it along: the next one may be of a frame whose
	 * lines are not cleared yet */
	void hand_over(uint64_t seq)
	{
		if (n_uploaded >= seq)
			return;
		const double t = now_s();
		std::vector<Upload> v;
		size_t end = 0;

		{
			std::lock_guard<std::mutex> l(m);

			while (!up.empty() && (v.empty() || (up.front().buf == v[0].buf && up.front().at == end))) {
				v.push_back(std::move(up.front()));
				up.pop_front();
				end = v.back().at + ((v.back().d.size() + LINE - 1) & ~(size_t)(LINE - 1));
			}
		}
		{
			std::unique_lock<std::mutex> l(m);

			while (n_cleared < v.back().clear) {
				cleared.wait_for(l, std::chrono::milliseconds(50));
				clearer->check();
			}
		}
		for (size_t i = 1; i < v.size(); i++) {
			v[0].d.resize(v[i].at - v[0].at);
			v[0].d.insert(v[0].d.end(), v[i].d.begin(), v[i].d.end());
			for (int k = 0; k < 2; k++)
				v[0].jobs[k].insert(v[0].jobs[k].end(), v[i].jobs[k].begin(), v[i].jobs[k].end());
		}
		v[0].buf->write(v[0].d.data(), v[0].d.size(), v[0].at);
		push(v[0].jobs);
		t_up += now_s() - t;
		{
			std::lock_guard<std::mutex> l(m);
			n_uploaded += v.size();
		}
		uploaded.notify_all();
	}
	/* the filtered rows of a plane that join in one transfer, once they are at least
	 * DOWN_MIN bytes of luma or end the picture: few, large transfers */
	void download(int p)
	{
		const double t = now_s();
		std::vector<std::shared_ptr<Group>> v;

		{
			std::lock_guard<std::mutex> l(m);
			size_t n = 0;

			while (n < rows[p].size() && (!n || (rows[p][n]->pic == rows[p][0]->pic &&
							     rows[p][n]->y0 == rows[p][n - 1]->y1)))
				n++;
			if (!n)
				return;
			const Picture *const pic = rows[p][0]->pic;

			if (rows[p][n - 1]->y1 < pic->h && n == rows[p].size() &&
			    (size_t)(rows[p][n - 1]->y1 - rows[p][0]->y0) * pic->stride[0] < DOWN_MIN)
				return;
			v.assign(rows[p].begin(), rows[p].begin() + n);
			rows[p].erase(rows[p].begin(), rows[p].begin() + n);
		}
		v[0]->pic->rows_down(p, v[0]->y0, v.back()->y1);
		t_down[p] += now_s() - t;
		for (auto &g : v)
			if (!--g->left)
				arrived(*g->frame);
	}

public:
	bool dead = false;

	Av1Card(int n, int n_pf, const void *l, size_t l_sz)
		: host_lines((const uint8_t *)l), lines_sz(l_sz), n_spe{ n_pf, n - n_pf }
	{
		const std::vector<uint8_t> z(AT_LINES + lines_sz);

		pf.reset(new Program(c, card_pf_spu, card_pf_spu_end - card_pf_spu));
		rc.reset(new Program(c, card_rc_spu, card_rc_spu_end - card_rc_spu));
		lines.reset(new Buf(c, z.size()));
		lines->write(z.data(), z.size());
		masks.reset(new Buf(c, sizeof(dav1d_masks)));
		masks->write(&dav1d_masks, sizeof(dav1d_masks));
		results.reset(new Buf(c, RES * RES_N));
		res_host.assign(RES * RES_N, 0);
		slots.resize(RES_N);
		results->write(res_host.data(), res_host.size());
		for (int i = 0; i < n; i++)
			spes.emplace_back(new Spe(i < n_pf ? *pf : *rc, lines->ea + LINE * (i >= n_pf)));
		submitter.reset(new Worker);
		clearer.reset(new Worker);
		finisher.reset(new Worker);
		for (auto &d : down)
			d.reset(new Worker);
	}
	~Av1Card()
	{
		finisher.reset();
		for (auto &d : down)
			d.reset();
		submitter.reset();
		clearer.reset();
		try {
			/* a job address of 0 ends a thread */
			if (!dead)
				push({ std::vector<uint32_t>(n_spe[0]), std::vector<uint32_t>(n_spe[1]) });
			for (auto &s : spes)
				if (!dead)
					s->wait();
		} catch (const std::exception &e) {
			fprintf(stderr, "av1 card: %s\n", e.what());
		}
		spes.clear();
		if (frames)
			fprintf(stderr, "av1 card: per frame packing %.2f ms, waiting %.2f ms; upload %.2f ms (%.0f KB); "
				"waiting for the filters %.2f ms, download %.2f / %.2f / %.2f ms\n", t_pack * 1e3 / frames,
				t_wait * 1e3 / frames, t_up * 1e3 / frames, bytes_up / 1024. / frames,
				t_fwait * 1e3 / frames, t_down[0] * 1e3 / frames, t_down[1] * 1e3 / frames,
				t_down[2] * 1e3 / frames);
	}
	void frame_start(const struct spe_card_frame &n)
	{
		while (frame.size() <= (size_t)n.idx)
			frame.emplace_back(new Frame);
		cur = frame[n.idx].get();
		struct spe_card_frame &f = cur->f;
		struct ir_frame &frame = cur->frame;

		batch.clear();
		cur->arena.reset();
		cur->scratch.reset();
		f = n;
		frame = *f.irf;
		frames++;
		drop_old();
		cur->pic = &picture(frame.cur, frame.stride, frame.h);
		for (int i = 0; i < 3; i++)
			frame.cur[i] = cur->pic->buf->ea + cur->pic->off[i];
		for (auto &r : frame.ref) {
			if (!f.inter || !r.data[0])
				continue;
			Picture &p = picture(r.data, r.stride, r.h);

			if (!p.valid)
				p.up();
			for (int i = 0; i < 3; i++)
				r.data[i] = p.buf->ea + p.off[i];
			if (r.done)
				r.done = line(r.done);
		}
		/* for the next frames, which wait for its rows */
		cur->pic->valid = true;
		const uint32_t claim_sz = LINE * ((frame.h + 63) >> 6);

		sw_frame(frame);
		if (!cur->edge || cur->edge->size < 3 * f.ipred_edge_sz)
			cur->edge.reset(), cur->edge.reset(new Buf(c, 3 * f.ipred_edge_sz));
		if (!cur->lpf || cur->lpf->size < f.lpf_sz)
			cur->lpf.reset(), cur->lpf.reset(new Buf(c, f.lpf_sz));
		if (!cur->claims || cur->claims->size < claim_sz) {
			if (cur->claims)
				old_claims.push_back(std::move(cur->claims));
			cur->claims.reset(new Buf(c, claim_sz));
		}
		/* the jobs of the frames that used these lines are done */
		const uint32_t own = line((uintptr_t)f.own) - lines->ea, own_sz = f.own_sz;
		const uint32_t done = line((uintptr_t)f.done) - lines->ea;
		Buf *const claims = cur->claims.get();

		const uint64_t k = cur->clear = ++n_clear;

		/* 9 slow commands (atomic flushes): not in front of the other frames' rows */
		clearer->add([this, own, own_sz, done, claims, claim_sz, k] {
			clear(*lines, own, own + own_sz);
			clear(*lines, done, done + LINE);
			clear(*claims, 0, claim_sz);
			std::lock_guard<std::mutex> l(m);
			n_cleared = k;
			cleared.notify_all();
		});
	}
	template <class F> void wait_for(F done)
	{
		const double t = now_s();
		std::unique_lock<std::mutex> l(m);

		while (!done()) {
			finished.wait_for(l, std::chrono::milliseconds(50));
			submitter->check();
			finisher->check();
			for (auto &d : down)
				d->check();
		}
		t_wait += now_s() - t;
	}
	/* until the frame's jobs are done and its rows are here */
	void frame_end(int idx)
	{
		wait_for([&] { return !frame[idx]->pending; });
	}
	void arrived(Frame &fr)
	{
		std::lock_guard<std::mutex> l(m);

		if (!--fr.pending)
			finished.notify_all();
	}
	void frame_host(const void *data)
	{
		const auto i = pics.find((uintptr_t)data);

		if (i != pics.end() && i->second)
			i->second->valid = false;
	}
	void submit(int prog, void *job) { batch.emplace_back(prog, job); }

	/* the collected jobs (a row's reconstruction, filters) in one upload, then to the rings */
	void flush()
	{
		std::vector<struct ir_job *> ir;
		std::vector<struct pf_spe_job *> pj;
		struct ip_job *ip = nullptr, kp;
		std::vector<struct ir_job> kr;
		std::vector<struct pf_spe_job> kf;
		size_t bound = 0;

		if (batch.empty())
			return;
		const double t0 = now_s();

		for (auto &b : batch)
			if (b.first == PROG_IR)
				ir.push_back((struct ir_job *)b.second);
			else if (b.first == PROG_IP)
				ip = (struct ip_job *)b.second;
			else
				pj.push_back((struct pf_spe_job *)b.second);
		batch.clear();
		if (!ir.empty() && !ip)
			throw std::runtime_error("a row without intra job");
		if (ip)
			bound += bound_rc(ir.empty() ? nullptr : ir[0], ip) + sizeof(struct ir_job) * ir.size();
		for (auto *j : pj)
			bound += bound_pf(j);

		const auto r = cur->arena.room(c, bound);
		const uint32_t ea = r.first->ea + r.second;
		const uint64_t seq = ++n_handed;
		const size_t n_jobs = ir.size() + !!ip + pj.size();
		uint64_t slot;

		if (n_jobs > RES_N)
			throw std::runtime_error("more jobs in a row than result slots");
		wait_for([&] { return res_next + n_jobs <= res_free + RES_N; });
		{
			std::lock_guard<std::mutex> l(m);
			slot = res_next, res_next += n_jobs;
		}
		std::vector<uint32_t> jobs[2];
		auto g = std::make_shared<Group>();
		Pack p;

		p.cf_pack = true;
		if (ip)
			pack_rc(p, ea, ir, ip, kr, kp);
		for (auto *j : pj)
			kf.push_back(pack_pf(p, j, ea));

		g->seq = seq, g->frame = cur, g->pic = cur->pic;
		if (ip) {
			for (size_t i = 0; i < ir.size(); i++) {
				to_slot(kr[i], slot);
				jobs[1].push_back(ea + p.add(&kr[i], sizeof(kr[i]), 1, 128));
				g->add(&ir[i]->status, slot++, 5);
			}
			to_slot(kp, slot);
			jobs[1].push_back((ea + p.add(&kp, sizeof(kp), 1, 128)) | 1);
			g->add(&ip->status, slot++, 3);
		}
		for (size_t i = 0; i < pj.size(); i++) {
			to_slot(kf[i], slot);
			jobs[0].push_back(ea + p.add(&kf[i], sizeof(kf[i]), 1, 128));
			g->add(&pj[i]->status, slot++, 3);
			if (pj[i]->type == PF_JOB_STRIPE) {
				g->y0 = g->y1 ? std::min(g->y0, pj[i]->y0) : pj[i]->y0;
				g->y1 = std::max(g->y1, pj[i]->y1);
			}
		}
		{
			std::lock_guard<std::mutex> l(m);

			for (auto &j : g->jobs)
				slots[j.slot % RES_N] = { j.status, j.ticks, false };
			res_filled = slot;
		}
		p.d.resize((p.d.size() + 127) & ~(size_t)127);
		if (p.d.size() > bound)
			throw std::runtime_error("row larger than its bound");
		cur->arena.take(p.d.size());
		bytes_up += p.d.size();
		/* as the SPEs leave them on a PS3, for the next frame's entropy pass */
		for (auto &x : p.clear)
			memset(x.first, 0, x.second);

		{
			std::lock_guard<std::mutex> l(m);

			up.push_back({ r.first, r.second, std::move(p.d), { std::move(jobs[0]), std::move(jobs[1]) }, cur->clear });
			cur->pending++;
		}
		submitter->add([this, seq] { hand_over(seq); });
		finisher->add([this, g] {
			const double t = now_s();

			finish(*g);
			t_fwait += now_s() - t;
			if (!g->y1) {
				arrived(*g->frame);
				return;
			}
			g->left = 3;
			for (int p = 0; p < 3; p++) {
				{
					std::lock_guard<std::mutex> l(m);
					rows[p].push_back(g);
				}
				down[p]->add([this, p] { download(p); });
			}
		});
		t_pack += now_s() - t0;
	}
	void wait(volatile int32_t *status)
	{
		flush();
		wait_for([&] { return __atomic_load_n(status, __ATOMIC_ACQUIRE) != -1; });
	}
};

static std::unique_ptr<Av1Card> card;

/* an error fails the frame, dav1d decodes the later ones on the host (not tested) */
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

extern "C" int dav1d_card_open(int n, int n_pf, const void *lines, size_t lines_sz)
{
	try {
		card.reset(new Av1Card(n, n_pf, lines, lines_sz));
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

extern "C" int dav1d_card_frame_end(int idx)
{
	return guarded([&] { card->frame_end(idx); });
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
