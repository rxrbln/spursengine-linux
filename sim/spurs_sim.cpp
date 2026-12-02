// SPDX-License-Identifier: GPL-2.0
/*
 * SpursEngine card simulator for libspurs (SPURS_SIM=libspurs-sim.so):
 * the driver's ioctls, the SP3 runtime ops for the host and for SPU
 * threads (run in the spuemu SPU interpreter), and a model of the decoder
 * services. The model decodes the PES stream with libavcodec and stores
 * the pictures in the tiled frame memory with the positions and side info
 * of docs/codecs.md, so everything between an application and the
 * hardware decoder runs as on the card.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "spu.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <cerrno>

extern "C" {
#include <libavcodec/avcodec.h>
#include <linux/spurs.h>
}

namespace {

using Clock = std::chrono::steady_clock;

enum {
	RC_OK = 0, RC_INVALID_COMMAND = 2, RC_INVALID_NAME = 3, RC_INVALID_OBJECT = 4,
	RC_INVALID_PARAM = 6, RC_FAILED = 9, RC_TIMEOUT = 0x0a, RC_SEGV = 0x0e,
	RC_SESSION_DELETED = 0x10,
};

const uint32_t INFINITE = 0xffffffff, PAYLOAD = SPURS_CMD_DATA_SIZE;

struct Obj {
	virtual ~Obj() {}
};

struct Mem : Obj {
	std::vector<uint8_t> d;
};

struct Queue : Obj {
	uint32_t depth, size;
	std::deque<std::vector<uint8_t>> m;
};

struct Sem : Obj {
	uint32_t max, val;
};

struct Card;

struct Killed {};
struct Exit {
	uint32_t reason, code;
	std::vector<uint8_t> data;
};

struct Thread : Obj {
	Card *card;
	std::vector<uint8_t> image, tdata = std::vector<uint8_t>(0x80);
	std::thread th;
	enum { INIT, RUNNING, STOPPED } state = INIT;
	std::vector<uint8_t> stop;			/* stop info as replied */
	std::atomic<bool> kill{false};
	void run();
	bool hook(Spu &s);
	~Thread() override;
};

struct Service;

struct Card {
	std::mutex mu;
	std::condition_variable cv;
	std::map<uint32_t, std::shared_ptr<Obj>> names;
	uint32_t next_name = 0x1000;
	struct Map {
		std::shared_ptr<Mem> mem;
		uint32_t off, size;
	};
	std::map<uint32_t, Map> maps;
	uint32_t next_ea = 0x10000000;
	bool dead = false;

	uint32_t add(std::shared_ptr<Obj> o)
	{
		uint32_t n = next_name++;
		names[n] = std::move(o);
		return n;
	}
	template <class T> std::shared_ptr<T> get(uint32_t n)
	{
		auto i = names.find(n);
		return i == names.end() ? nullptr : std::dynamic_pointer_cast<T>(i->second);
	}
	uint8_t *ea_ptr(uint64_t ea, uint32_t n)
	{
		std::lock_guard<std::mutex> l(mu);
		auto i = maps.upper_bound(uint32_t(ea));
		if (i == maps.begin() || ea >> 32)
			return nullptr;
		--i;
		if (ea + n > uint64_t(i->first) + i->second.size)
			return nullptr;
		return i->second.mem->d.data() + i->second.off + (ea - i->first);
	}
	/* lock held; waits for pred until timeout_ms; false on timeout or teardown */
	template <class P> bool wait(std::unique_lock<std::mutex> &l, uint32_t timeout_ms, P pred,
				     Thread *self = nullptr)
	{
		auto ok = [&] { return dead || (self && self->kill) || pred(); };
		if (timeout_ms == INFINITE)
			cv.wait(l, ok);
		else
			cv.wait_until(l, Clock::now() + std::chrono::milliseconds(timeout_ms), ok);
		if (self && self->kill)
			throw Killed();
		return !dead && pred();
	}
	uint32_t op(uint16_t op, uint8_t *p, uint32_t len, uint32_t *rlen, Thread *self);
	uint32_t service_create(uint8_t *p, uint32_t len, uint32_t *rlen);
	uint32_t wait_stop(std::unique_lock<std::mutex> &l, std::shared_ptr<Thread> t, uint8_t *p,
			   uint32_t *rlen, Thread *self);
	uint32_t queue_put(std::shared_ptr<Queue> q, const uint8_t *data, uint32_t n);
	void shutdown();
};

uint32_t W(const uint8_t *p, int i)
{
	return be32(p + 4 * i);
}

void SW(uint8_t *p, int i, uint32_t v)
{
	wbe32(p + 4 * i, v);
}

/* ---------------------------------------------------------------- decoder service model */

struct Service : Obj {
	Card *card;
	uint32_t id;				/* 2 MPEG-2, 3 H.264, 4 VC-1 */
	int ip;					/* 0 MPEG-2, 1 H.264 and VC-1 */
	bool too_small = false;			/* VC-1: created for 720 x 576 or less, decodes nothing */
	uint32_t cq_name, eq_name, stream_name, user_name, frame_name, side_name;
	std::shared_ptr<Queue> cq, eq;
	std::shared_ptr<Mem> stream, frame, side;
	std::thread th;
	bool stopping = false;

	uint32_t wr = 0, req_id = 0;
	bool eos = false, drained = false;
	std::vector<uint8_t> pes;
	AVCodecContext *av = nullptr;
	AVPacket *pkt = nullptr;
	AVFrame *fr = nullptr;
	struct Pic {
		uint32_t m5, m6, slot;
		std::vector<uint8_t> si;
	};
	std::deque<AVFrame *> ready;
	bool slot_used[8] = {};
	unsigned int held = 0;

	void run();
	void send(std::initializer_list<uint32_t> w);
	void request();
	void notify(const uint8_t *m);
	void parse(bool all);
	void decode(const uint8_t *data, size_t n, int64_t pts);
	void deliver();
	void store(AVFrame *f, unsigned int slot);
	~Service() override;
};

void Service::send(std::initializer_list<uint32_t> w)
{
	std::vector<uint8_t> m(4 * w.size());
	int i = 0;

	for (uint32_t v : w)
		SW(m.data(), i++, v);
	std::unique_lock<std::mutex> l(card->mu);
	card->wait(l, INFINITE, [&] { return stopping || eq->m.size() < eq->depth; });
	if (stopping || card->dead)
		return;
	eq->m.push_back(m);
	card->cv.notify_all();
}

void Service::request()
{
	send({ 0x30000, ++req_id, uint32_t(ip), 0, 0, 0, wr, wr });
}

/* libavcodec takes the VC-1 headers in front of the first frame as extradata */
static bool vc1_open(AVCodecContext *av, const uint8_t *data, size_t n)
{
	size_t i = 0;

	while (i + 4 <= n && (data[i] || data[i + 1] || data[i + 2] != 1 || data[i + 3] != 0x0d))
		i++;
	if (i + 4 > n || !i)
		return false;
	av_freep(&av->extradata);
	av->extradata = (uint8_t *)av_mallocz(i + AV_INPUT_BUFFER_PADDING_SIZE);
	memcpy(av->extradata, data, i);
	av->extradata_size = i;
	return avcodec_open2(av, nullptr, nullptr) >= 0;
}

void Service::decode(const uint8_t *data, size_t n, int64_t pts)
{
	if (!avcodec_is_open(av) && (!data || !vc1_open(av, data, n)))
		return;
	if (data) {
		av_new_packet(pkt, n);
		memcpy(pkt->data, data, n);
		pkt->pts = pts;
	}
	if (avcodec_send_packet(av, data ? pkt : nullptr) < 0)
		fprintf(stderr, "spurs-sim: decoder rejected an access unit\n");
	av_packet_unref(pkt);
	while (avcodec_receive_frame(av, fr) >= 0) {
		if (!too_small)
			ready.push_back(av_frame_clone(fr));
		av_frame_unref(fr);
	}
}

/* split the collected bytes at PES headers: one access unit each */
void Service::parse(bool all)
{
	auto is_pes = [&](size_t i) {
		return i + 9 <= pes.size() && !pes[i] && !pes[i + 1] && pes[i + 2] == 1 &&
		       pes[i + 3] == (id == 4 ? 0xfd : 0xe0) &&
		       (pes[i + 6] & 0xc0) == 0x80;
	};
	size_t start = 0;

	while (start < pes.size() && !is_pes(start))
		start++;
	while (start < pes.size()) {
		size_t hl = 9 + pes[start + 8], next = start + hl;
		int64_t pts = AV_NOPTS_VALUE;

		while (next < pes.size() && !is_pes(next))
			next++;
		if (next >= pes.size() && !all)
			break;
		if (pes[start + 7] & 0x80) {
			const uint8_t *t = &pes[start + 9];
			pts = int64_t(t[0] >> 1 & 7) << 30 | int64_t(t[1]) << 22 | int64_t(t[2] >> 1) << 15 |
			      int64_t(t[3]) << 7 | t[4] >> 1;
		}
		if (start + hl < next)
			decode(&pes[start + hl], next - start - hl, pts);
		start = next;
	}
	pes.erase(pes.begin(), pes.begin() + start);
}

void Service::notify(const uint8_t *m)
{
	uint32_t nwr = W(m, 4), size = stream->d.size();
	bool end = m[12];

	for (uint32_t o = wr; o != nwr; o = (o + 1) % size)
		pes.push_back(stream->d[o]);
	wr = nwr;
	if (end) {
		parse(true);
		pes.clear();
		decode(nullptr, 0, 0);
		if (avcodec_is_open(av))
			avcodec_flush_buffers(av);
		eos = true;
	} else {
		parse(false);
		request();
	}
}

/* the documented frame memory surface */
static size_t tiled(uint32_t x, uint32_t g, uint32_t f)
{
	uint32_t t = (x >> 5) & 63, r = g >> 4;
	uint32_t block = 256 * ((r >> 2) & 1023) + 32 * ((t >> 3) & 7) + 8 * (r & 3) + (t & 7);
	uint32_t in = (2 * ((x >> 3) & 3) + f) * 128 + (g & 15) * 8 + (x & 7);

	if (r & 1)
		in ^= 0x200;
	return 1024 * size_t(block) + in;
}

void Service::store(AVFrame *f, unsigned int slot)
{
	uint32_t w = f->width, h = f->height, cl = f->crop_left, ct = f->crop_top;
	uint32_t vw = w - cl - f->crop_right, vh = h - ct - f->crop_bottom;
	/* a different, partly unaligned column per slot exercises the converter */
	uint32_t col = (3 * slot + 1) % 23, gbase = slot * 1024, m5, m6 = 0;
	uint8_t *fm = frame->d.data();
	std::vector<uint8_t> si(0x180, 0);

	for (int i = 0; i < 0x180 / 4; i++)
		SW(si.data(), i, 0x7fffffff);
	auto put = [&](uint32_t x, uint32_t g, uint32_t fl, uint8_t v) { fm[tiled(x, g, fl)] = v; };
	if (id == 4) {
		/* the decoded size in macroblocks, luma border 32 columns and 2 rows, chroma 4 rows below */
		uint32_t ah = (h + 15) & ~15u, r0 = 2 * gbase + 2, rc = r0 + ah + 4, x0 = 32 + 8 * col;

		m5 = 2 * col << 19 | gbase << 3;
		m6 = slot + 1;
		for (uint32_t y = 0; y < ah; y++)
			for (uint32_t x = 0; x < w; x++)
				put(x0 + x, (r0 + y) >> 1, (r0 + y) & 1,
				    f->data[0][std::min(y, h - 1) * f->linesize[0] + x]);
		for (uint32_t y = 0; y < ah / 2; y++)
			for (uint32_t x = 0; x < (w + 1) / 2; x++) {
				uint32_t sy = std::min(y, (h + 1) / 2 - 1);
				put(x0 + 2 * x, (rc + y) >> 1, (rc + y) & 1, f->data[1][sy * f->linesize[1] + x]);
				put(x0 + 2 * x + 1, (rc + y) >> 1, (rc + y) & 1, f->data[2][sy * f->linesize[2] + x]);
			}
		SW(si.data(), 0x50 / 4, ah - h);
		vw = w;
		vh = ah;
		SW(si.data(), 0xd0 / 4, f->pict_type == AV_PICTURE_TYPE_I ? 1 : f->pict_type == AV_PICTURE_TYPE_P ? 2 : 3);
	} else if (ip == 1) {
		uint32_t x0 = 32 + 4 * col + ((cl & ~7u) >> 1) + (cl & 7), xc0 = x0 - (cl & 1);
		uint32_t g0 = gbase + 3 * (ct >> 2) + 2;

		m5 = col << 19 | gbase << 3;
		for (uint32_t y = 0; y < vh; y++) {
			uint32_t l = y >> 1, g = g0 + 3 * (l >> 1) + 2 * (l & 1);
			for (uint32_t x = 0; x < vw; x++)
				put(x0 + x, g, y & 1, f->data[0][(y + ct) * f->linesize[0] + x + cl]);
		}
		for (uint32_t c = 0; c < (vh + 1) / 2; c++) {
			uint32_t g = g0 + 3 * (c >> 1) + 1, sy = (c + ct / 2);
			for (uint32_t x = 0; x < (vw + 1) / 2; x++) {
				put(xc0 + 2 * x, g, c & 1, f->data[1][sy * f->linesize[1] + x + cl / 2]);
				put(xc0 + 2 * x + 1, g, c & 1, f->data[2][sy * f->linesize[2] + x + cl / 2]);
			}
		}
		SW(si.data(), 0x2c / 4, cl);
		SW(si.data(), 0x38 / 4, f->crop_right);
		SW(si.data(), 0x44 / 4, ct);
		SW(si.data(), 0x50 / 4, f->crop_bottom);
	} else {
		uint32_t ym5 = gbase, ym6 = gbase + 600, xm = 4 * col;

		m5 = (xm / 4) << 20 | ym5 << 3;
		m6 = (xm / 4) << 20 | ym6 << 3;
		vw = w;
		vh = h;
		for (uint32_t y = 0; y < h; y++)
			for (uint32_t x = 0; x < w; x++)
				put(xm + x, (2 * ym5 + y) >> 1, (2 * ym5 + y) & 1, f->data[0][y * f->linesize[0] + x]);
		for (uint32_t y = 0; y < (h + 1) / 2; y++)
			for (uint32_t x = 0; x < (w + 1) / 2; x++) {
				put(xm + 2 * x, (2 * ym6 + y) >> 1, (2 * ym6 + y) & 1, f->data[1][y * f->linesize[1] + x]);
				put(xm + 2 * x + 1, (2 * ym6 + y) >> 1, (2 * ym6 + y) & 1, f->data[2][y * f->linesize[2] + x]);
			}
	}
	SW(si.data(), 0x0c / 4, 0);
	SW(si.data(), 0x14 / 4, 0);
	SW(si.data(), 0x24 / 4, id == 3 ? w : vw);
	SW(si.data(), 0x28 / 4, id == 3 ? h : vh);
	SW(si.data(), 0xc4 / 4, !(f->flags & AV_FRAME_FLAG_INTERLACED));
	SW(si.data(), 0xc8 / 4, !!(f->flags & AV_FRAME_FLAG_TOP_FIELD_FIRST));
	/* like the card: 0x7fffffff marks a missing PTS / DTS */
	SW(si.data(), 0xdc / 4, 0x7fffffff);
	SW(si.data(), 0xe8 / 4, 0x7fffffff);
	SW(si.data(), 0xec / 4, 0x7fffffff);
	if (f->pts != AV_NOPTS_VALUE && id != 4) {
		SW(si.data(), 0xdc / 4, uint32_t(f->pts >> 32 & 1));
		SW(si.data(), 0xe0 / 4, uint32_t(f->pts));
	}
	memcpy(side->d.data() + slot * 0x180, si.data(), 0x180);
	slot_used[slot] = true;
	held++;
	send({ 0x50000, 0, uint32_t(ip), frame_name, 0, m5, m6, side_name, slot * 0x180u, 0x180, 0x1234 });
}

void Service::deliver()
{
	while (held < 2 && !ready.empty()) {
		unsigned int slot = 0;

		while (slot_used[slot])
			slot++;
		store(ready.front(), slot);
		av_frame_free(&ready.front());
		ready.pop_front();
	}
	if (eos && ready.empty() && !held) {
		eos = false;
		send({ 0x60000, 0, uint32_t(ip), 0 });
	}
}

void Service::run()
{
	for (;;) {
		std::vector<uint8_t> m;
		{
			std::unique_lock<std::mutex> l(card->mu);
			card->wait(l, INFINITE, [&] { return stopping || !cq->m.empty(); });
			if (stopping || card->dead)
				return;
			m = std::move(cq->m.front());
			cq->m.pop_front();
			card->cv.notify_all();
		}
		if (m.size() < 12)
			continue;
		switch (W(m.data(), 0)) {
		case 0x0a:
			send({ 0x70000, 0, uint32_t(ip), 0x00010002, 0x00030004 });
			break;
		case 6:
			eos = false;
			pes.clear();
			request();
			break;
		case 3:
			if (m.size() >= 0x14)
				notify(m.data());
			break;
		case 5:
			if (m.size() >= 0x24) {
				uint32_t slot = W(m.data(), 7) / 0x180;
				if (slot < 8 && slot_used[slot]) {
					slot_used[slot] = false;
					held--;
				}
			}
			break;
		}
		deliver();
	}
}

Service::~Service()
{
	{
		std::lock_guard<std::mutex> l(card->mu);
		stopping = true;
		card->cv.notify_all();
	}
	if (th.joinable())
		th.join();
	for (auto *f : ready)
		av_frame_free(&f);
	av_frame_free(&fr);
	av_packet_free(&pkt);
	avcodec_free_context(&av);
}

uint32_t Card::service_create(uint8_t *p, uint32_t len, uint32_t *rlen)
{
	uint32_t id = W(p, 0);
	const AVCodec *codec;

	if (len < 0x24 || id < 2 || id > 4)
		return RC_INVALID_PARAM;
	codec = avcodec_find_decoder(id == 3 ? AV_CODEC_ID_H264 : id == 4 ? AV_CODEC_ID_VC1 : AV_CODEC_ID_MPEG2VIDEO);
	if (!codec)
		return RC_FAILED;
	auto s = std::make_shared<Service>();
	s->card = this;
	s->id = id;
	s->ip = id != 2;
	s->too_small = id == 4 && W(p, 4) <= 720 && W(p, 5) <= 576;
	s->av = avcodec_alloc_context3(codec);
	s->av->apply_cropping = 0;
	s->av->thread_count = 1;
	if (id != 4 && avcodec_open2(s->av, codec, nullptr) < 0)
		return RC_FAILED;
	s->pkt = av_packet_alloc();
	s->fr = av_frame_alloc();
	s->cq = std::make_shared<Queue>();
	s->cq->depth = 16;
	s->cq->size = 0x40;
	s->eq = std::make_shared<Queue>();
	s->eq->depth = 16;
	s->eq->size = 0x40;
	s->stream = std::make_shared<Mem>();
	s->stream->d.resize(W(p, 6));
	auto user = std::make_shared<Mem>();
	user->d.resize(W(p, 7));
	s->frame = std::make_shared<Mem>();
	s->frame->d.resize(32 << 20);
	s->side = std::make_shared<Mem>();
	s->side->d.resize(W(p, 8));
	s->cq_name = add(s->cq);
	s->eq_name = add(s->eq);
	s->stream_name = add(s->stream);
	s->user_name = add(user);
	s->frame_name = add(s->frame);
	s->side_name = add(s->side);
	const uint32_t r[10] = { s->cq_name, s->eq_name, s->stream_name, s->user_name, s->frame_name,
				 s->side_name, uint32_t(s->stream->d.size()), uint32_t(user->d.size()),
				 uint32_t(s->frame->d.size()), uint32_t(s->side->d.size()) };
	SW(p, 0, add(s));
	SW(p, 1, sizeof(r));
	for (int i = 0; i < 10; i++)
		SW(p + 0x10, i, r[i]);
	*rlen = 0x10 + sizeof(r);
	s->th = std::thread([sp = s.get()] { sp->run(); });
	return RC_OK;
}

/* ---------------------------------------------------------------- SPE threads */

void Thread::run()
{
	auto spu = std::make_unique<Spu>();
	uint32_t reason = 5, code = 0;
	std::vector<uint8_t> data;

	try {
		spu->load(image.data(), image.size());
		for (int r = 0; r < 3; r++)
			memcpy(spu->R[3 + r].b, tdata.data() + 16 * r, 16);
		spu->ilimit = ~0ull;
		spu->ea_map = [this](uint64_t ea, uint32_t n) { return card->ea_ptr(ea, n); };
		spu->hook = [this](Spu &s) { return hook(s); };
		spu->call(be32(image.data() + 0x18), {}, 0x3fff0, false);
	} catch (Exit &e) {
		reason = e.reason;
		code = e.code;
		data = e.data;
	} catch (Killed &) {
		reason = 13;
	} catch (std::exception &e) {
		fprintf(stderr, "spurs-sim: SPU thread fault: %s\n", e.what());
		reason = 9;
	}
	std::lock_guard<std::mutex> l(card->mu);
	stop.assign(0x30 + data.size(), 0);
	SW(stop.data(), 1, 7);
	SW(stop.data(), 4, code << 16);
	SW(stop.data(), 5, spu->pc);
	SW(stop.data(), 6, reason);
	SW(stop.data(), 7, data.size());
	memcpy(stop.data() + 0x30, data.data(), data.size());
	state = STOPPED;
	card->cv.notify_all();
}

bool Thread::hook(Spu &s)
{
	uint32_t in = be32(s.LS + s.pc), code = in & 0x3fff;

	if (kill)
		throw Killed();
	if (in >> 21)
		return false;
	if (code == 0x3000 || code == 0x3100) {
		uint32_t pk = be32(s.LS + s.pc + 4) & 0x3fff0, rlen = 0;
		uint8_t *pkt = s.LS + pk, buf[PAYLOAD];
		uint32_t len = be32(pkt), op = be32(pkt + 4), rc;

		if (len > PAYLOAD)
			s.fail("runtime call payload %#x", len);
		memcpy(buf, pkt + 0x10, PAYLOAD);
		if (op == 0x35) {
			uint32_t off = W(buf, 0), n = W(buf, 1);
			rc = off + n <= tdata.size() ? RC_OK : RC_INVALID_PARAM;
			if (!rc)
				memcpy(buf, tdata.data() + off, n);
			rlen = n;
		} else {
			rc = card->op(op, buf, len, &rlen, this);
		}
		memcpy(pkt + 0x10, buf, rlen < PAYLOAD ? rlen : PAYLOAD);
		wbe32(pkt + 4, rc);
		s.pc += 8;
		return true;
	}
	if (code == 0x3001) {
		uint32_t pk = be32(s.LS + s.pc + 4) & 0x3fff0, n = be32(s.LS + pk + 0x1c);
		Exit e{ 4, 0, std::vector<uint8_t>(s.LS + pk + 0x20, s.LS + pk + 0x20 + (n < 0x200 ? n : 0x200)) };
		throw e;
	}
	if ((code & 0x3f00) == 0x2000)
		throw Exit{ 5, code, {} };
	s.fail("stop %#x", code);
	return true;
}

Thread::~Thread()
{
	kill = true;
	card->cv.notify_all();
	if (th.joinable())
		th.join();
}

/* ---------------------------------------------------------------- runtime ops */

uint32_t Card::queue_put(std::shared_ptr<Queue> q, const uint8_t *data, uint32_t n)
{
	if (n > q->size)
		return RC_INVALID_PARAM;
	if (q->m.size() >= q->depth)
		return RC_FAILED;
	q->m.emplace_back(data, data + n);
	cv.notify_all();
	return RC_OK;
}

uint32_t Card::wait_stop(std::unique_lock<std::mutex> &l, std::shared_ptr<Thread> t, uint8_t *p,
			 uint32_t *rlen, Thread *self)
{
	uint32_t name = W(p, 0);

	if (!wait(l, INFINITE, [&] { return t->state == Thread::STOPPED; }, self))
		return RC_SESSION_DELETED;
	memcpy(p, t->stop.data(), t->stop.size());
	SW(p, 0, name);
	*rlen = t->stop.size();
	return RC_OK;
}

uint32_t Card::op(uint16_t op, uint8_t *p, uint32_t len, uint32_t *rlen, Thread *self)
{
	std::unique_lock<std::mutex> l(mu);
	uint32_t ea, n;

	*rlen = 0;
	if (dead)
		return RC_SESSION_DELETED;
	switch (op) {
	case 0x00: case 0x07:
		SW(p, 0, 1); SW(p, 1, 5); SW(p, 2, 0); SW(p, 3, 1); SW(p, 4, 2); SW(p, 5, 18);
		*rlen = 0x18;
		return RC_OK;
	case 0x05: case 0x18:
		return RC_OK;
	case 0x08: {
		auto i = names.find(W(p, 0));
		if (i == names.end())
			return RC_INVALID_NAME;
		SW(p, 0, add(i->second));
		*rlen = 4;
		return RC_OK;
	}
	case 0x09: case 0x0b: case 0x23: case 0x39: {
		auto i = names.find(W(p, 0));
		if (i == names.end())
			return RC_INVALID_NAME;
		auto o = i->second;
		names.erase(i);
		l.unlock();		/* thread and service teardown joins their threads */
		o.reset();
		return RC_OK;
	}
	case 0x10: {
		auto m = std::make_shared<Mem>();
		n = (W(p, 3) + 127) & ~127u;
		if (!n || n > (256u << 20))
			return RC_INVALID_PARAM;
		m->d.resize(n);
		SW(p, 0, add(m));
		SW(p, 1, n);
		SW(p, 2, 0);
		*rlen = 12;
		return RC_OK;
	}
	case 0x15: {
		auto m = get<Mem>(W(p, 0));
		uint32_t off = W(p, 1), size = W(p, 2), al = W(p, 4) >= 12 && W(p, 4) < 28 ? 1u << W(p, 4) : 4096;
		if (!m)
			return RC_INVALID_NAME;
		if (off + size > m->d.size() || !size)
			return RC_INVALID_PARAM;
		ea = (next_ea + al - 1) & ~(al - 1);
		next_ea = (ea + size + 4095) & ~4095u;
		maps[ea] = { m, off, size };
		SW(p, 0, ea);
		*rlen = 4;
		return RC_OK;
	}
	case 0x16:
		return maps.erase(W(p, 0)) ? RC_OK : RC_INVALID_PARAM;
	case 0x20: {
		auto t = std::make_shared<Thread>();
		uint32_t iea = W(p, 8), isize = W(p, 9);
		l.unlock();
		uint8_t *img = ea_ptr(iea, isize);
		l.lock();
		if (!img || isize < 52)
			return RC_SEGV;
		t->card = this;
		t->image.assign(img, img + isize);
		SW(p, 0, add(t));
		*rlen = 4;
		return RC_OK;
	}
	case 0x24: {
		auto t = get<Thread>(W(p, 0));
		n = W(p, 7);
		if (!t)
			return RC_INVALID_NAME;
		if (t->state != Thread::INIT || n > 0x200)
			return RC_FAILED;
		memset(t->tdata.data(), 0, t->tdata.size());
		memcpy(t->tdata.data(), p + 0x20, n < 0x80 ? n : 0x80);
		t->state = Thread::RUNNING;
		t->th = std::thread([tp = t.get()] { tp->run(); });
		if (!(W(p, 1) & 1) || self)
			return RC_OK;
		return wait_stop(l, t, p, rlen, self);
	}
	case 0x25: {
		auto t = get<Thread>(W(p, 0));
		if (!t)
			return RC_INVALID_NAME;
		return wait_stop(l, t, p, rlen, self);
	}
	case 0x38:
		return service_create(p, len, rlen);
	case 0x40: {
		auto s = std::make_shared<Sem>();
		s->max = W(p, 1);
		s->val = W(p, 2);
		SW(p, 0, add(s));
		*rlen = 8;
		return RC_OK;
	}
	case 0x42: {
		auto s = get<Sem>(W(p, 0));
		if (!s)
			return RC_INVALID_NAME;
		if (!wait(l, W(p, 3), [&] { return s->val > 0; }, self))
			return RC_TIMEOUT;
		s->val--;
		return RC_OK;
	}
	case 0x43: {
		auto s = get<Sem>(W(p, 0));
		if (!s)
			return RC_INVALID_NAME;
		if (s->val >= s->max)
			return RC_FAILED;
		s->val++;
		cv.notify_all();
		return RC_OK;
	}
	case 0x44: {
		auto q = std::make_shared<Queue>();
		q->depth = W(p, 1);
		q->size = W(p, 2);
		if (!q->depth || q->size < 0x10 || q->size > 0x350)
			return RC_INVALID_PARAM;
		SW(p, 0, add(q));
		*rlen = 8;
		return RC_OK;
	}
	case 0x46: {
		auto q = get<Queue>(W(p, 0));
		if (!q)
			return RC_INVALID_NAME;
		if (!wait(l, W(p, 3), [&] { return !q->m.empty(); }, self))
			return RC_TIMEOUT;
		auto m = std::move(q->m.front());
		q->m.pop_front();
		cv.notify_all();
		SW(p, 3, m.size());
		memcpy(p + 0x10, m.data(), m.size());
		*rlen = 0x10 + m.size();
		return RC_OK;
	}
	case 0x47: {
		auto q = get<Queue>(W(p, 0));
		n = W(p, 3);
		if (!q)
			return RC_INVALID_NAME;
		if (0x10 + n > len)
			return RC_INVALID_PARAM;
		return queue_put(q, p + 0x10, n);
	}
	case 0x4f: {
		uint32_t k = W(p, 0);
		std::vector<std::shared_ptr<Obj>> objs;
		unsigned int idx = 0;
		if (!k || k > 32 || 0x10 * (k + 1) > len)
			return RC_INVALID_PARAM;
		for (uint32_t i = 0; i < k; i++) {
			auto it = names.find(W(p, 4 * (i + 1)));
			objs.push_back(it == names.end() ? nullptr : it->second);
		}
		auto ready = [&] {
			for (idx = 0; idx < k; idx++) {
				auto q = std::dynamic_pointer_cast<Queue>(objs[idx]);
				auto s = std::dynamic_pointer_cast<Sem>(objs[idx]);
				if ((q && !q->m.empty()) || (s && s->val))
					return true;
			}
			return false;
		};
		if (!wait(l, W(p, 1), ready, self))
			return RC_TIMEOUT;
		SW(p, 0, idx);
		SW(p, 1, 0);
		SW(p, 2, 0);
		if (auto q = std::dynamic_pointer_cast<Queue>(objs[idx])) {
			auto m = std::move(q->m.front());
			q->m.pop_front();
			SW(p, 3, m.size());
			memcpy(p + 0x10, m.data(), m.size());
			*rlen = 0x10 + m.size();
		} else {
			std::dynamic_pointer_cast<Sem>(objs[idx])->val--;
			SW(p, 3, 0);
			*rlen = 0x10;
		}
		cv.notify_all();
		return RC_OK;
	}
	}
	return RC_INVALID_COMMAND;
}

void Card::shutdown()
{
	std::map<uint32_t, std::shared_ptr<Obj>> all;
	{
		std::lock_guard<std::mutex> l(mu);
		dead = true;
		all.swap(names);
		maps.clear();
		cv.notify_all();
	}
	all.clear();
}

/* ---------------------------------------------------------------- driver interface */

int sim_ioctl(void *ctx, unsigned long req, void *arg)
{
	Card *c = static_cast<Card *>(ctx);

	switch (req) {
	case SPURS_IOC_INFO: {
		auto *i = static_cast<spurs_info *>(arg);
		memset(i, 0, sizeof(*i));
		i->vendor = 0x102f;
		i->device = 0x01ba;
		i->num_spe = 4;
		i->pcie_lanes = 1;
		i->units = 0xf;
		i->fw_state = SPURS_FW_RUNNING;
		i->slm_size = 2;
		i->max_transfer = 1 << 20;
		i->bar_size = 0x800000;
		return 0;
	}
	case SPURS_IOC_STATE: {
		auto *s = static_cast<spurs_state *>(arg);
		memset(s, 0, sizeof(*s));
		s->fw_state = SPURS_FW_RUNNING;
		s->clk_mode = 1;
		return 0;
	}
	case SPURS_IOC_BOOT:
		memset(static_cast<spurs_boot *>(arg)->status, 0, 8);
		return 0;
	case SPURS_IOC_SESSION_ID:
		*static_cast<uint32_t *>(arg) = 1;
		return 0;
	case SPURS_IOC_CMD: {
		auto *cmd = static_cast<spurs_cmd *>(arg);
		uint32_t rlen;
		if (cmd->len > PAYLOAD || cmd->op == 0x0f)
			return -EINVAL;
		cmd->status = c->op(cmd->op, cmd->data, cmd->len, &rlen, nullptr);
		cmd->len = rlen;
		cmd->spd_status = 0;
		return 0;
	}
	case SPURS_IOC_XFER: {
		auto *x = static_cast<spurs_xfer *>(arg);
		const uint8_t *p = x->cmd.data;
		uint32_t dir = W(p, 0), off = W(p, 2), n = W(p, 6);
		if (x->cmd.op != 0x0f || (x->addr & 127) || (x->size & 127) || n > x->size ||
		    (x->dir == SPURS_XFER_TO_CARD) != (dir == 1))
			return -EINVAL;
		std::lock_guard<std::mutex> l(c->mu);
		auto m = c->get<Mem>(W(p, 1));
		if (!m)
			x->cmd.status = RC_INVALID_NAME;
		else if ((off & 127) || uint64_t(off) + x->size > m->d.size())
			x->cmd.status = RC_INVALID_PARAM;
		else {
			if (dir == 1)
				memcpy(m->d.data() + off, (const void *)uintptr_t(x->addr), x->size);
			else
				memcpy((void *)uintptr_t(x->addr), m->d.data() + off, x->size);
			x->cmd.status = RC_OK;
		}
		return 0;
	}
	}
	return -ENOTTY;
}

void sim_close(void *ctx)
{
	Card *c = static_cast<Card *>(ctx);

	c->shutdown();
	delete c;
}

struct Transport {
	int (*ioctl)(void *, unsigned long, void *);
	void (*close)(void *);
} transport = { sim_ioctl, sim_close };

} // namespace

extern "C" __attribute__((visibility("default"))) int spurs_sim_open(int index, const void **t, void **ctx)
{
	if (index) {
		errno = ENODEV;
		return -1;
	}
	*t = &transport;
	*ctx = new Card;
	return 0;
}
