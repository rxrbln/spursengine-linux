// SPDX-License-Identifier: GPL-2.0
/*
 * FFmpeg's H.264 and MPEG-2 SPE decoders (the PS3 tree's host build) with
 * their jobs run by the unmodified PS3 SPU programs on the SpursEngine:
 * linked with --wrap for the host emulation's job functions. Functional
 * test, one job at a time; the memory a job uses is mirrored in card
 * memory, byte swapped where the PPU side is big-endian.
 *
 * PS3_SPU_DIR: the directory of the SPU programs, PS3_SPES: SPEs per
 * MPEG-2 picture.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <map>
#include <memory>
#include <mutex>
#include <sched.h>
#include <unistd.h>
#include "mirror.hpp"
extern "C" {
#include "h264_spe.h"
#include "mpeg2_spe.h"
}

static double spe_s;

struct Backend {
	Card c;
	std::map<uintptr_t, std::unique_ptr<Region>> regions;
	std::map<std::string, std::unique_ptr<Program>> programs;
	std::vector<std::unique_ptr<Spe>> m2, sl, lf;
	std::unique_ptr<Buf> queue, claim;
	uint32_t tail = 0;
	unsigned long jobs = 0, pictures = 0;
	uint64_t ticks[3] = {};

	Region &map(void *p, size_t n, unsigned int el)
	{
		auto &r = regions[(uintptr_t)p];

		if (!r || r->size != n || r->el != el)
			r.reset(), r.reset(new Region(c, p, n, el));
		return *r;
	}
	uint32_t in(uint64_t p, size_t n, unsigned int el)
	{
		Region &r = map((void *)(uintptr_t)p, n, el);

		r.up();
		return r.ea();
	}
	Program &program(const char *name)
	{
		auto &p = programs[name];
		const char *dir = getenv("PS3_SPU_DIR");

		if (!p)
			p.reset(new Program(c, (std::string(dir ? dir : ".") + "/" + name).c_str()));
		return *p;
	}
	~Backend()
	{
		const uint32_t e[2] = { 0, 0 };

		fprintf(stderr, "card: %lu jobs, %lu pictures; SPE time (decrementer) slices %.1f ms, loop filter %.1f ms, MPEG-2 %.1f ms; "
			"host wall time: upload %.2f s, download %.2f s, jobs %.2f s\n", jobs, pictures, ticks[0] / 16666.667,
			ticks[1] / 16666.667, ticks[2] / 16666.667, up_s, down_s, spe_s);
		try {
			for (auto &s : m2)
				s->send_ea(0);
			for (auto &s : lf)
				s->send_ea(0);
			if (!sl.empty()) {
				queue->poke(256 + 8 * (tail % 64), e, 2);
				tail++;
				queue->poke(4, &tail, 1);
			}
			for (auto *v : { &m2, &lf, &sl })
				for (auto &s : *v)
					if (s->wait().reason != SP3_STOP_APP_EXIT)
						fprintf(stderr, "card: a program did not end by itself\n");
		} catch (const std::exception &x) {
			fprintf(stderr, "card: %s\n", x.what());
		}
	}
};

static Backend &be()
{
	static Backend b;

	return b;
}

static std::mutex lock;

[[noreturn]] static void fail(const std::exception &e)
{
	size_t n = 0;

	for (auto &r : be().regions)
		n += r.second ? r.second->buf.size : 0;
	fprintf(stderr, "card: after %lu jobs, %zu regions of %zu bytes\n", be().jobs, be().regions.size(), n);
	fprintf(stderr, "card: %s\n", e.what());
	_exit(3);
}

extern "C" void __wrap_ff_m2_spu_host_job(struct m2_spe_job *j)
{
	std::lock_guard<std::mutex> g(lock);
	struct m2_spe_claim *claim = (struct m2_spe_claim *)(uintptr_t)j->claim;
	const struct m2_spe_slice *hs = (const struct m2_spe_slice *)(uintptr_t)j->slices;

	if (j->copy_only || !claim) {
		fprintf(stderr, "card: unexpected MPEG-2 job\n");
		_exit(3);
	}
	if (claim->next >= j->nb_slices)
		return;
	try {
		Backend &b = be();
		const char *n = getenv("PS3_SPES");
		const unsigned int nspe = n ? atoi(n) : 1;

		while (b.m2.size() < nspe)
			b.m2.emplace_back(new Spe(b.program("mpeg2_spu")));

		struct m2_spe_job k = *j;
		const size_t ys = (size_t)j->linesize * 16 * j->mb_height, cs = (size_t)j->uvlinesize * 8 * j->mb_height;

		for (int i = 0; i < 3; i++) {
			k.cur[i] = b.in(j->cur[i], i ? cs : ys, 1);
			k.last[i] = j->last[i] ? b.in(j->last[i], i ? cs : ys, 1) : 0;
			k.next[i] = j->next[i] ? b.in(j->next[i], i ? cs : ys, 1) : 0;
		}
		for (int i = 0; i < M2_VLC_NB; i++) {
			const bool rl = i >= M2_VLC_RL_MPEG1;
			/* { int16 level; int8 len; uint8 run } or two int16 */
			std::vector<uint8_t> t(j->vlc_size[i]);
			const uint8_t *v = (const uint8_t *)(uintptr_t)j->vlc[i];
			static std::map<uintptr_t, std::unique_ptr<Buf>> vlc;
			auto &vb = vlc[j->vlc[i]];

			if (!vb) {
				for (size_t o = 0; o < t.size(); o += 4) {
					swap_copy(&t[o], v + o, 2, 2);
					swap_copy(&t[o + 2], v + o + 2, 2, rl ? 1 : 2);
				}
				vb.reset(new Buf(b.c, t.size()));
				vb->write(t.data(), t.size());
			}
			k.vlc[i] = vb->ea;
		}
		/* the slices' data with the reader's padding, at their quadword phases */
		std::vector<struct m2_spe_slice> cards(hs, hs + j->nb_slices);
		std::vector<uint8_t> str;
		std::vector<uint32_t> at;

		for (auto &s : cards) {
			const uint8_t *d = (const uint8_t *)(uintptr_t)s.data;
			const size_t o = ((str.size() + 15) & ~(size_t)15) + (s.data & 15);

			str.resize(o + s.size + 64);
			memcpy(&str[o], d, s.size + 64);
			at.push_back(o);
		}
		Buf sb(b.c, str.size()), lb(b.c, cards.size() * sizeof(cards[0])), jb(b.c, nspe * sizeof(k));
		const uint32_t zero[32] = {};

		if (!b.claim)
			b.claim.reset(new Buf(b.c, 128));
		Buf &cb = *b.claim;

		sb.write(str.data(), str.size());
		for (size_t i = 0; i < cards.size(); i++) {
			cards[i].data = sb.ea + at[i];
			sw(cards[i].data), sw(cards[i].size), sw(cards[i].mb_y);
		}
		lb.write(cards.data(), cards.size() * sizeof(cards[0]));
		cb.poke(0, zero, 32);
		k.slices = lb.ea;
		k.claim = cb.ea;

		sw32(&k.mb_width, k.pad0);
		for (auto *a : { &k.cur, &k.last, &k.next, &k.mirror })
			swa(*a);
		for (auto *a : { &k.intra_matrix, &k.inter_matrix, &k.chroma_intra_matrix, &k.chroma_inter_matrix })
			swa(*a);
		swa(k.vlc), swa(k.vlc_size);
		sw(k.slices), sw(k.nb_slices), sw(k.claim);
		for (unsigned int i = 0; i < nspe; i++)
			jb.write(&k, sizeof(k), i * sizeof(k));

		const double t = now_s();

		for (unsigned int i = 0; i < nspe; i++)
			b.m2[i]->send_ea(jb.ea + i * sizeof(k));
		for (unsigned int i = 0; i < nspe; i++)
			try {
				if (b.m2[i]->recv() != 1)
					throw std::runtime_error("unexpected MPEG-2 mailbox message");
			} catch (const std::exception &e) {
				uint8_t l[128];

				cb.read(l, 128);
				fprintf(stderr, "card: SPE %u of job %lu: slice %u of %u claimed\n", i, b.jobs,
					spurs_be32(l), j->nb_slices);
				for (auto &s : b.m2)
					fprintf(stderr, "card: %s\n", s->describe().c_str());
				throw;
			}
		spe_s += now_s() - t;
		for (int i = 0; i < 3; i++)
			b.map((void *)(uintptr_t)j->cur[i], i ? cs : ys, 1).down();
		j->status = 0, j->mbs = 0;
		memset(j->ticks, 0, sizeof(j->ticks));
		for (unsigned int i = 0; i < nspe; i++) {
			jb.read(&k, sizeof(k), i * sizeof(k));
			sw(k.status), sw(k.mbs), swa(k.ticks);
			j->status |= k.status;
			j->mbs += k.mbs;
			for (int q = 0; q < M2_SPE_T_NB; q++)
				j->ticks[q] += k.ticks[q];
		}
		b.ticks[2] += j->ticks[M2_SPE_T_TOTAL];
		claim->next = j->nb_slices;
		b.jobs++;
		b.pictures++;
	} catch (const std::exception &e) {
		fail(e);
	}
}

static void wait_done(uint64_t progress)
{
	volatile struct h264_spe_progress *p = (volatile struct h264_spe_progress *)(uintptr_t)progress;

	while (p && !p->done)
		sched_yield();
	__sync_synchronize();
}

/* the picture's planes and per MB tables: mapped, uploaded, EAs into the job */
template <class J> static std::vector<Region *> picture(Backend &b, const J *j, J &k)
{
	const size_t mbs = (size_t)j->mb_stride * j->mb_height;
	std::vector<Region *> v;
	const auto add = [&](uint64_t p, size_t n, unsigned int el) -> uint64_t {
		if (!p)
			return 0;
		v.push_back(&b.map((void *)(uintptr_t)p, n, el));
		v.back()->up();
		return v.back()->ea();
	};

	for (int i = 0; i < 3; i++)
		k.data[i] = add(j->data[i], i ? (size_t)j->uvlinesize * 8 * j->mb_height :
				(size_t)j->linesize * 16 * j->mb_height, 1);
	k.mb_type = add(j->mb_type, mbs * 4, 4);
	k.qscale_table = add(j->qscale_table, mbs, 1);
	for (int l = 0; l < 2; l++) {
		k.motion_val[l] = add(j->motion_val[l], (size_t)j->b_stride * 4 * j->mb_height * 4, 2);
		k.ref_index[l] = add(j->ref_index[l], mbs * 4, 1);
	}
	k.non_zero_count = add(j->non_zero_count, mbs * 48, 1);
	k.slice_table = add(j->slice_table, mbs * 2, 2);
	k.cbp_table = add(j->cbp_table, mbs * 2, 2);
	for (uint64_t *p : { k.data, k.data + 1, k.data + 2, &k.mb_type, &k.qscale_table, k.motion_val, k.motion_val + 1,
			     k.ref_index, k.ref_index + 1, &k.non_zero_count, &k.slice_table, &k.cbp_table })
		sw(*p);
	return v;
}

extern "C" void __wrap_ff_h264_spu_host_job(struct h264_spe_slice *j)
{
	for (unsigned int l = 0; l < j->list_count; l++)
		for (unsigned int i = 0; i < j->ref_count[l]; i++)
			wait_done(j->ref_list[l][i].progress);
	wait_done(j->col_progress);

	std::lock_guard<std::mutex> g(lock);

	try {
		Backend &b = be();
		struct h264_spe_slice k = *j;
		const size_t ys = (size_t)j->linesize * 16 * j->mb_height, cs = (size_t)j->uvlinesize * 8 * j->mb_height;
		const size_t mbs = (size_t)j->mb_stride * j->mb_height;

		if (b.sl.empty()) {
			struct h264_spe_queue q[2] = {};

			/* two queue lines, the second one always empty; the ring at 256 */
			b.queue.reset(new Buf(b.c, 256 + 64 * 8));
			std::vector<uint8_t> z(b.queue->size);

			b.queue->write(z.data(), z.size());
			for (auto &l : q) {
				l.size = 64;
				l.ring = b.queue->ea + 256;
				sw(l.size), sw(l.ring);
			}
			for (int i = 0; i < 2; i++) {
				uint32_t w[32];

				for (int n = 0; n < 32; n++)
					w[n] = spurs_be32((uint8_t *)&q[i] + 4 * n);
				b.queue->poke(128 * i, w, 32);
			}
			b.sl.emplace_back(new Spe(b.program("h264_spu")));
			b.sl[0]->send_ea(b.queue->ea);
			b.sl[0]->send_ea(b.queue->ea + 128);
		}

		const std::vector<Region *> out = picture(b, j, k);

		k.col_mb_type = j->col_mb_type ? b.in(j->col_mb_type, mbs * 4, 4) : 0;
		for (int l = 0; l < 2; l++) {
			k.col_motion_val[l] = j->col_motion_val[l] ?
				b.in(j->col_motion_val[l], (size_t)j->b_stride * 4 * j->mb_height * 4, 2) : 0;
			k.col_ref_index[l] = j->col_ref_index[l] ? b.in(j->col_ref_index[l], mbs * 4, 1) : 0;
		}
		k.col_progress = 0;
		for (int l = 0; l < 2; l++)
			for (int i = 0; i < H264_SPE_MAX_REFS; i++) {
				struct h264_spe_ref &r = k.ref_list[l][i];

				for (int p = 0; p < 3; p++) {
					r.data[p] = r.data[p] ? b.in(r.data[p], p ? cs : ys, 1) : 0;
					sw(r.data[p]);
				}
				r.progress = 0;
				sw(r.long_ref);
			}

		const uint8_t *bits = (const uint8_t *)(uintptr_t)j->bitstream;
		const unsigned int phase = j->bitstream & 15;
		std::vector<uint8_t> str(phase + j->bitstream_size + 64);
		Buf sb(b.c, str.size()), jb(b.c, sizeof(k)), pb(b.c, 128);
		const uint8_t zero[128] = {};

		memcpy(&str[phase], bits, j->bitstream_size + H264_SPE_STREAM_TAIL);
		sb.write(str.data(), str.size());
		pb.write(zero, 128);
		k.bitstream = sb.ea + phase;
		k.progress = pb.ea;

		sw32(&k.mb_width, k.data);
		sw(k.col_mb_type), swa(k.col_motion_val), swa(k.col_ref_index);
		sw(k.bitstream), sw(k.progress);
		sw32(&k.bitstream_size, k.cabac_state);
		jb.write(&k, sizeof(k));

		const uint32_t e[2] = { 0, jb.ea };
		const double t = now_s();
		uint32_t p[2] = {};

		b.queue->poke(256 + 8 * (b.tail % 64), e, 2);
		b.tail++;
		b.queue->poke(4, &b.tail, 1);
		while (!p[1]) {
			uint8_t l[128];

			pb.read(l, 128);
			p[0] = spurs_be32(l);
			p[1] = spurs_be32(l + 4);
			if (now_s() > t + 10)
				throw std::runtime_error("the H.264 slice program does not finish; " + b.sl[0]->describe());
		}
		spe_s += now_s() - t;
		for (Region *r : out)
			r->down();
		jb.read(&k, sizeof(k));
		sw(k.end_mb_x), sw(k.end_mb_y), sw(k.status), swa(k.ticks);
		j->end_mb_x = k.end_mb_x;
		j->end_mb_y = k.end_mb_y;
		j->status = k.status;
		memcpy(j->ticks, k.ticks, sizeof(k.ticks));
		b.ticks[0] += k.ticks[H264_SPE_T_TOTAL];
		b.jobs++;
		if (j->progress) {
			volatile struct h264_spe_progress *hp = (volatile struct h264_spe_progress *)(uintptr_t)j->progress;

			hp->next_mb = p[0];
			__sync_synchronize();
			hp->done = 1;
		}
	} catch (const std::exception &e) {
		fail(e);
	}
}

extern "C" void __wrap_ff_h264_spu_lf_host_job(struct h264_spe_lf *j)
{
	if (j->copy_only) {
		fprintf(stderr, "card: unexpected H.264 copy job\n");
		_exit(3);
	}
	for (unsigned int i = 0; i < j->nb_slices; i++)
		wait_done(j->slice[i].progress);

	std::lock_guard<std::mutex> g(lock);

	try {
		Backend &b = be();
		struct h264_spe_lf k = *j;
		Buf jb(b.c, sizeof(k));

		if (b.lf.empty())
			b.lf.emplace_back(new Spe(b.program("h264_spu_lf")));
		const std::vector<Region *> r = picture(b, j, k);

		k.picture_progress = 0;
		for (unsigned int i = 0; i < j->nb_slices; i++) {
			const struct h264_spe_progress *p = (const struct h264_spe_progress *)(uintptr_t)j->slice[i].progress;

			if (p)
				k.slice[i].end_mb = p->next_mb;
			k.slice[i].progress = 0;
		}
		for (auto &s : k.slice)
			sw32(&s.slice_num, &s + 1);
		sw32(&k.mb_width, &k.picture_progress);
		sw32(k.ref2frm, k.slice);
		sw32(&k.copy_only, k.pad2);
		jb.write(&k, sizeof(k));

		const double t = now_s();

		b.lf[0]->send_ea(jb.ea);
		if (b.lf[0]->recv() != H264_SPE_LF_PICTURE)
			throw std::runtime_error("unexpected loop filter mailbox message");
		spe_s += now_s() - t;
		for (int i = 0; i < 3; i++)
			r[i]->down();
		jb.read(&k, sizeof(k));
		sw(k.status), swa(k.ticks);
		j->status = k.status;
		memcpy(j->ticks, k.ticks, sizeof(k.ticks));
		b.ticks[1] += k.ticks[H264_SPE_T_TOTAL];
		b.jobs++;
		b.pictures++;
		if (j->picture_progress) {
			volatile struct h264_spe_progress *hp =
				(volatile struct h264_spe_progress *)(uintptr_t)j->picture_progress;

			hp->next_mb = j->mb_height;
			__sync_synchronize();
			hp->done = 1;
		}
	} catch (const std::exception &e) {
		fail(e);
	}
}
