// SPDX-License-Identifier: GPL-2.0
/*
 * ChaCha20, AES-128-CTR, SHA-256 and PBKDF2-HMAC-SHA256 on the SpursEngine's
 * SPEs: published test vectors, random data against the host reference,
 * throughput on 1, 2 and 4 SPEs.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <algorithm>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <thread>
#include "ps3spe.hpp"
#include "crypto_job.h"
#include "ref.h"

typedef std::vector<uint8_t> Bytes;

static uint32_t be(uint32_t v) { return __builtin_bswap32(v); }
static uint64_t be64(uint64_t v) { return __builtin_bswap64(v); }
static int failures;

static Bytes hex(const char *s)
{
	Bytes b;

	if (strlen(s) % 2)
		throw std::runtime_error("odd hex string");
	for (; s[0] && s[1]; s += 2) {
		unsigned int v;

		sscanf(s, "%2x", &v);
		b.push_back(v);
	}
	return b;
}

static Bytes str(const char *s) { return Bytes(s, s + strlen(s)); }

static void expect(const std::string &what, const Bytes &got, const Bytes &want, bool quiet = false)
{
	const bool ok = got == want;

	failures += !ok;
	if (!ok || !quiet)
		printf("%-52s %s\n", what.c_str(), ok ? "ok" : "MISMATCH");
}

static void add_counter(uint32_t op, uint8_t iv[16], uint64_t blocks)
{
	if (op == JOB_CHACHA20) {
		uint32_t c;

		memcpy(&c, iv, 4);
		c += blocks;
		memcpy(iv, &c, 4);
		return;
	}
	for (int i = 15; i >= 0 && blocks; i--) {
		blocks += iv[i];
		iv[i] = blocks;
		blocks >>= 8;
	}
}

static void ref_cipher(uint32_t op, const Bytes &key, const Bytes &iv, uint8_t *p, size_t n)
{
	(op == JOB_CHACHA20 ? ref_chacha20 : ref_aes128_ctr)(key.data(), iv.data(), p, n);
}

struct Times {
	double in = 0, run = 0, out = 0;
	double ticks = 0, wait = 0;	/* slowest SPE of each job round */
};

struct Derive {
	Bytes pass, salt;
	uint32_t iterations;
	size_t bytes;
};

struct Engine {
	Card &c;
	Program prog;
	Buf jobs, results;
	std::vector<std::unique_ptr<Spe>> spe;
	std::unique_ptr<Buf> data, desc;
	const size_t segment;
	uint32_t seq = 0;
	Times t;

	Engine(Card &card, const char *elf, unsigned int nspe, size_t seg = 32 << 20)
		: c(card), prog(card, elf), jobs(card, nspe * sizeof(crypto_job)),
		  results(card, nspe * sizeof(crypto_result)), segment(seg)
	{
		for (unsigned int i = 0; i < nspe; i++)
			spe.emplace_back(new Spe(prog));
	}
	~Engine()
	{
		try {
			for (auto &s : spe)
				s->send_ea(0);
			for (auto &s : spe)
				if (s->wait().reason != SP3_STOP_APP_EXIT)
					failures++, printf("SPU program did not exit\n");
		} catch (const std::exception &e) {
			failures++;
			printf("SPU exit: %s\n", e.what());
		}
	}

	static void need(Card &c, std::unique_ptr<Buf> &b, size_t n)
	{
		if (!b || b->size < n) {
			b.reset();
			b.reset(new Buf(c, n));
		}
	}

	/* one job per SPE at most */
	void run(std::vector<crypto_job> &j)
	{
		std::vector<crypto_result> r(j.size());

		for (size_t i = 0; i < j.size(); i++) {
			j[i].result_ea = be64(results.ea + i * sizeof(crypto_result));
			j[i].seq = be(++seq);
		}
		jobs.write(j.data(), j.size() * sizeof(crypto_job));
		const double t0 = now_s();

		for (size_t i = 0; i < j.size(); i++)
			spe[i]->send_ea(jobs.ea + i * sizeof(crypto_job));
		for (size_t i = 0; i < j.size(); i++)
			if (spe[i]->recv(Spe::OUT_INTR, 60) != be(j[i].seq))
				throw std::runtime_error("wrong job number from the SPE");
		t.run += now_s() - t0;
		results.read(r.data(), r.size() * sizeof(crypto_result));
		uint32_t ticks = 0, wait = 0;

		for (size_t i = 0; i < j.size(); i++) {
			if (r[i].seq != j[i].seq)
				throw std::runtime_error("stale result block");
			if (be(r[i].ticks) > ticks)
				ticks = be(r[i].ticks), wait = be(r[i].wait);
		}
		t.ticks += ticks;
		t.wait += wait;
	}

	void write(Buf &b, const void *p, size_t n)
	{
		const double t0 = now_s();

		b.write(p, n);
		t.in += now_s() - t0;
	}
	void read(Buf &b, void *p, size_t n)
	{
		const double t0 = now_s();

		b.read(p, n);
		t.out += now_s() - t0;
	}

	void cipher(uint32_t op, const Bytes &key, Bytes iv, uint8_t *p, size_t n)
	{
		const size_t unit = 16384;

		while (n) {
			const size_t m = std::min(n, segment), units = (m + unit - 1) / unit;
			std::vector<crypto_job> j;
			size_t done = 0;

			need(c, data, m);
			write(*data, p, m);
			for (size_t i = 0; i < spe.size(); i++) {
				const size_t end = std::min(m, units * (i + 1) / spe.size() * unit);
				crypto_job k = {};

				if (end == done)
					continue;
				k.op = be(op);
				k.ea = be64(data->ea + done);
				k.count = be64(end - done);
				memcpy(k.key, key.data(), key.size());
				memcpy(k.iv, iv.data(), 16);
				add_counter(op, k.iv, done / (op == JOB_CHACHA20 ? 64 : 16));
				j.push_back(k);
				done = end;
			}
			run(j);
			read(*data, p, m);
			add_counter(op, iv.data(), m / (op == JOB_CHACHA20 ? 64 : 16));
			p += m;
			n -= m;
		}
	}

	/* any number of messages of any length; the last piece of a segment may continue in the next */
	std::vector<Bytes> sha256(const std::vector<const Bytes *> &msg)
	{
		struct Piece {
			size_t msg;
			sha_msg d;
		};
		std::vector<Bytes> digest(msg.size(), Bytes(32));
		std::vector<Piece> pieces;
		Bytes stage;
		uint32_t state[8];

		const auto flush = [&] {
			std::vector<std::vector<Piece *>> list(spe.size());
			std::vector<uint64_t> load(spe.size());
			std::vector<sha_msg> d;
			std::vector<crypto_job> j;
			std::vector<size_t> first(spe.size());

			if (pieces.empty())
				return;
			for (auto &p : pieces) {
				const size_t s = std::min_element(load.begin(), load.end()) - load.begin();

				list[s].push_back(&p);
				load[s] += be64(p.d.bytes) + 64;
			}
			need(c, data, stage.size());
			need(c, desc, pieces.size() * sizeof(sha_msg));
			for (size_t s = 0; s < list.size(); s++) {
				first[s] = d.size();
				for (auto *p : list[s]) {
					d.push_back(p->d);
					d.back().ea = be64(data->ea + be64(p->d.ea));
				}
				if (list[s].empty())
					continue;
				crypto_job k = {};

				k.op = be(JOB_SHA256);
				k.ea = be64(desc->ea + first[s] * sizeof(sha_msg));
				k.count = be64(list[s].size());
				j.push_back(k);
			}
			if (!stage.empty())
				write(*data, stage.data(), stage.size());
			write(*desc, d.data(), d.size() * sizeof(sha_msg));
			run(j);
			read(*desc, d.data(), d.size() * sizeof(sha_msg));
			for (size_t s = 0; s < list.size(); s++)
				for (size_t i = 0; i < list[s].size(); i++) {
					const Piece &p = *list[s][i];
					const sha_msg &r = d[first[s] + i];

					memcpy(p.d.last ? (void *)digest[p.msg].data() : state, r.state, 32);
				}
			pieces.clear();
			stage.clear();
		};

		for (size_t m = 0; m < msg.size(); m++) {
			size_t done = 0;

			for (int i = 0; i < 8; i++)
				state[i] = be(ref_sha256_iv[i]);
			for (;;) {
				const size_t left = msg[m]->size() - done, room = segment - stage.size();
				const size_t n = left <= room ? left : room & ~(size_t)63;
				const bool last = n == left;
				Piece p = {};

				/* a message longer than a segment starts on an empty one */
				if ((!last && !done && !stage.empty()) || pieces.size() >= segment / sizeof(sha_msg)) {
					flush();
					continue;
				}
				p.msg = m;
				p.d.ea = be64(stage.size());
				p.d.bytes = be64(n);
				p.d.before = be64(done);
				p.d.last = be(last);
				memcpy(p.d.state, state, 32);
				stage.insert(stage.end(), msg[m]->begin() + done, msg[m]->begin() + done + n);
				stage.resize((stage.size() + 127) & ~(size_t)127);
				pieces.push_back(p);
				done += n;
				if (last)
					break;
				flush();
			}
		}
		flush();
		return digest;
	}

	std::vector<Bytes> pbkdf2(const std::vector<Derive> &in)
	{
		struct Unit {
			size_t item, block;
			kdf_lane l;
		};
		std::map<uint32_t, std::vector<Unit>> by_iterations;
		std::vector<Bytes> out;

		for (size_t i = 0; i < in.size(); i++) {
			uint32_t inner[8], outer[8], u[8];

			out.emplace_back(in[i].bytes);
			ref_hmac_setup(in[i].pass.data(), in[i].pass.size(), inner, outer);
			for (size_t b = 0; b * 32 < in[i].bytes; b++) {
				Unit n = { i, b, {} };

				ref_pbkdf2_u1(inner, outer, in[i].salt.data(), in[i].salt.size(), b + 1, u);
				for (int w = 0; w < 8; w++) {
					n.l.inner[w] = be(inner[w]);
					n.l.outer[w] = be(outer[w]);
					n.l.u[w] = n.l.t[w] = be(u[w]);
				}
				by_iterations[in[i].iterations].push_back(n);
			}
		}
		for (auto &g : by_iterations) {
			std::vector<kdf_lane> l;
			std::vector<crypto_job> j;
			const size_t quads = (g.second.size() + 3) / 4;
			size_t done = 0;

			for (auto &u : g.second)
				l.push_back(u.l);
			need(c, desc, l.size() * sizeof(kdf_lane));
			write(*desc, l.data(), l.size() * sizeof(kdf_lane));
			for (size_t i = 0; i < spe.size(); i++) {
				const size_t end = std::min(l.size(), quads * (i + 1) / spe.size() * 4);
				crypto_job k = {};

				if (end == done)
					continue;
				k.op = be(JOB_PBKDF2);
				k.iterations = be(g.first);
				k.ea = be64(desc->ea + done * sizeof(kdf_lane));
				k.count = be64(end - done);
				j.push_back(k);
				done = end;
			}
			run(j);
			read(*desc, l.data(), l.size() * sizeof(kdf_lane));
			for (size_t i = 0; i < l.size(); i++) {
				const Unit &u = g.second[i];

				memcpy(&out[u.item][32 * u.block], l[i].t, std::min<size_t>(32, in[u.item].bytes - 32 * u.block));
			}
		}
		return out;
	}
};

/* published vectors, on the card or (e == nullptr) the host reference */
static void vectors(Engine *e)
{
	const std::string on = e ? "card: " : "host: ";
	const auto cipher = [&](const char *name, uint32_t op, const Bytes &key, const Bytes &iv, Bytes p, const Bytes &want) {
		if (e)
			e->cipher(op, key, iv, p.data(), p.size());
		else
			ref_cipher(op, key, iv, p.data(), p.size());
		expect(on + name, p, want);
	};
	const auto sha = [&](const char *name, const Bytes &m, const char *want) {
		Bytes d(32);

		if (e)
			d = e->sha256({ &m })[0];
		else
			ref_sha256(m.data(), m.size(), d.data());
		expect(on + name, d, hex(want));
	};
	const auto kdf = [&](const char *name, const Derive &d, const char *want) {
		Bytes o(d.bytes);

		if (e)
			o = e->pbkdf2({ d })[0];
		else
			ref_pbkdf2(d.pass.data(), d.pass.size(), d.salt.data(), d.salt.size(), d.iterations, o.data(), o.size());
		expect(on + name, o, hex(want));
	};
	const Bytes k32 = hex("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f");
	const Bytes k16(k32.begin(), k32.begin() + 16);

	cipher("ChaCha20 block, RFC 8439 2.3.2", JOB_CHACHA20, k32, hex("01000000000000090000004a00000000"), Bytes(64),
	       hex("10f1e7e4d13b5915500fdd1fa32071c4c7d1f4c733c068030422aa9ac3d46c4e"
		   "d2826446079faa0914c2d705d98b02a2b5129cd1de164eb9cbd083e8a2503c4e"));
	cipher("ChaCha20 encryption, RFC 8439 2.4.2", JOB_CHACHA20, k32, hex("01000000000000000000004a00000000"),
	       str("Ladies and Gentlemen of the class of '99: If I could offer you only one tip for the future, sunscreen would be it."),
	       hex("6e2e359a2568f98041ba0728dd0d6981e97e7aec1d4360c20a27afccfd9fae0b"
		   "f91b65c5524733ab8f593dabcd62b3571639d624e65152ab8f530c359f0861d8"
		   "07ca0dbf500d6a6156a38e088a22b65e52bc514d16ccf806818ce91ab7793736"
		   "5af90bbf74a35be6b40b8eedf2785e42874d"));
	cipher("AES-128 block, FIPS 197 C.1", JOB_AES128_CTR, k16, hex("00112233445566778899aabbccddeeff"), Bytes(16),
	       hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
	cipher("AES-128-CTR, SP 800-38A F.5.1", JOB_AES128_CTR, hex("2b7e151628aed2a6abf7158809cf4f3c"),
	       hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff"),
	       hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51"
		   "30c81c46a35ce411e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710"),
	       hex("874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff"
		   "5ae4df3edbd5d35e5b4f09020db03eab1e031dda2fbe03d1792170a0f3009cee"));
	sha("SHA-256 \"abc\"", str("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
	sha("SHA-256 56 bytes", str("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
	    "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
	sha("SHA-256 empty", Bytes(), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
	sha("SHA-256 10^6 times \"a\"", Bytes(1000000, 'a'), "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
	kdf("PBKDF2, RFC 7914 11, c=1", { str("passwd"), str("salt"), 1, 64 },
	    "55ac046e56e3089fec1691c22544b605f94185216dde0465e68b9d57c20dacbc"
	    "49ca9cccf179b645991664b39d77ef317c71b845b1e30bd509112041d3a19783");
	kdf("PBKDF2, RFC 7914 11, c=80000", { str("Password"), str("NaCl"), 80000, 64 },
	    "4ddcd8f60b98be21830cee5ef22701f9641a4418d04c0414aeff08876b34ab56"
	    "a1d425a1225833549adb841b51c9b3176a272bdebba1d078478f62b397f33c8d");
}

static Bytes random_bytes(std::mt19937_64 &g, size_t n)
{
	Bytes b(n);
	size_t i;

	for (i = 0; i + 8 <= n; i += 8) {
		const uint64_t v = g();

		memcpy(&b[i], &v, 8);
	}
	for (; i < n; i++)
		b[i] = g();
	return b;
}

static void parallel(size_t n, const std::function<void(size_t)> &f)
{
	const unsigned int cpus = std::max(1u, std::thread::hardware_concurrency());
	std::vector<std::thread> th;

	for (unsigned int c = 0; c < cpus; c++)
		th.emplace_back([=, &f] {
			for (size_t i = c; i < n; i += cpus)
				f(i);
		});
	for (auto &t : th)
		t.join();
}

static void randomized(Engine &e, std::mt19937_64 &g)
{
	const size_t sizes[] = { 1, 15, 16, 17, 63, 64, 65, 127, 511, 512, 513, 1000, 4095, 16383, 16384, 16385,
				 32769, 65535, 65536, 65537, 200001, 1048577 };
	const int before = failures;
	unsigned int n = 0;

	for (const uint32_t op : { JOB_CHACHA20, JOB_AES128_CTR })
		for (const size_t s : sizes) {
			const Bytes key = random_bytes(g, op == JOB_CHACHA20 ? 32 : 16);
			Bytes iv = random_bytes(g, 16), p = random_bytes(g, s), want = p;

			/* carries through the AES counter block */
			if (op == JOB_AES128_CTR && n % 3)
				memset(&iv[n % 3 == 1 ? 0 : 8], 0xff, n % 3 == 1 ? 16 : 8), iv[15] -= 3 + n % 7;
			ref_cipher(op, key, iv, want.data(), s);
			e.cipher(op, key, iv, p.data(), s);
			expect("cipher " + std::to_string(op) + " of " + std::to_string(s) + " bytes", p, want, true);
			n++;
		}

	std::vector<Bytes> m;
	std::vector<const Bytes *> mp;

	for (size_t s = 0; s < 200; s++)
		m.push_back(random_bytes(g, s));
	for (const size_t s : { 8127, 8128, 8183, 8184, 8191, 8192, 8193, 8247, 8248, 8256, 16383, 16384, 16385, 24576, 65536, 70001, 300007 })
		m.push_back(random_bytes(g, s));
	for (int i = 0; i < 100; i++)
		m.push_back(random_bytes(g, g() % 20000));
	std::shuffle(m.begin(), m.end(), g);
	for (auto &x : m)
		mp.push_back(&x);
	const auto d = e.sha256(mp);

	for (size_t i = 0; i < m.size(); i++, n++) {
		Bytes w(32);

		ref_sha256(m[i].data(), m[i].size(), w.data());
		expect("SHA-256 of " + std::to_string(m[i].size()) + " bytes", d[i], w, true);
	}

	std::vector<Derive> k;

	for (int i = 0; i < 23; i++)
		k.push_back({ random_bytes(g, g() % 150), random_bytes(g, g() % 150), (uint32_t)(1 + g() % 4 * 333), 1 + g() % 130 });
	const auto o = e.pbkdf2(k);

	for (size_t i = 0; i < k.size(); i++, n++) {
		Bytes w(k[i].bytes);

		ref_pbkdf2(k[i].pass.data(), k[i].pass.size(), k[i].salt.data(), k[i].salt.size(), k[i].iterations, w.data(), w.size());
		expect("PBKDF2 " + std::to_string(i), o[i], w, true);
	}
	printf("random data: %zu SPEs, %zu byte segments, %u checks, %d mismatches\n", e.spe.size(), e.segment, n, failures - before);
}

static const double TICK = 100e6 / 6;	/* SPU decrementer, docs/runtime.md */

static void report(const char *what, Engine &e, double work, const char *unit)
{
	const Times &t = e.t;

	printf("%-26s %zu SPE: %7.1f %s compute (%.4f s, SPU %.4f s, %2.0f%% DMA wait), to card %.3f s, back %.3f s, total %.1f\n",
	       what, e.spe.size(), work / t.run, unit, t.run, t.ticks / TICK, t.ticks ? 100 * t.wait / t.ticks : 0.0,
	       t.in, t.out, work / (t.in + t.run + t.out));
	e.t = Times();
}

static void bench(Card &c, const char *elf, std::mt19937_64 &g)
{
	const size_t n = 64 << 20;
	const Bytes src = random_bytes(g, n);
	const Bytes iv = hex("01000000000000090000004a00000000");
	std::vector<Bytes> big, small, one(1, random_bytes(g, 8 << 20));
	std::vector<Derive> k;
	std::map<uint32_t, Bytes> want;

	for (size_t i = 0; i < n; i += 16384)
		big.emplace_back(src.begin() + i, src.begin() + i + 16384);
	for (size_t i = 0; i < n / 4; i += 1024)
		small.emplace_back(src.begin() + i, src.begin() + i + 1024);
	for (int i = 0; i < 48; i++)
		k.push_back({ random_bytes(g, 16), random_bytes(g, 16), 50000, 32 });
	std::vector<Bytes> keys(k.size(), Bytes(32));

	parallel(k.size(), [&](size_t i) {
		ref_pbkdf2(k[i].pass.data(), 16, k[i].salt.data(), 16, k[i].iterations, keys[i].data(), 32);
	});
	for (const uint32_t op : { JOB_CHACHA20, JOB_AES128_CTR }) {
		const size_t unit = 1 << 20;

		want[op] = src;
		parallel(n / unit, [&](size_t i) {
			Bytes v = iv;

			add_counter(op, v.data(), i * unit / (op == JOB_CHACHA20 ? 64 : 16));
			ref_cipher(op, Bytes(src.begin(), src.begin() + 32), v, &want[op][i * unit], unit);
		});
	}
	for (unsigned int s = 1; s <= 4; s *= 2) {
		Engine e(c, elf, s, n);

		for (const uint32_t op : { JOB_CHACHA20, JOB_AES128_CTR }) {
			const char *const name = op == JOB_CHACHA20 ? "ChaCha20 64 MiB" : "AES-128-CTR 64 MiB";
			Bytes p = src;

			e.cipher(op, Bytes(src.begin(), src.begin() + (op == JOB_CHACHA20 ? 32 : 16)), iv, p.data(), n);
			report(name, e, n / 1e6, "MB/s");
			expect(name, p, want[op], true);
		}
		const auto hash = [&](const char *name, const std::vector<Bytes> &m) {
			std::vector<const Bytes *> mp;
			std::vector<Bytes> w(m.size(), Bytes(32));
			double bytes = 0;

			for (auto &x : m)
				mp.push_back(&x), bytes += x.size();
			const auto d = e.sha256(mp);

			report(name, e, bytes / 1e6, "MB/s");
			parallel(m.size(), [&](size_t i) { ref_sha256(m[i].data(), m[i].size(), w[i].data()); });
			for (size_t i = 0; i < m.size(); i++)
				expect(name, d[i], w[i], true);
		};
		hash("SHA-256 4096 x 16 KiB", big);
		hash("SHA-256 16384 x 1 KiB", small);
		hash("SHA-256 1 x 8 MiB", one);
		const auto o = e.pbkdf2(k);

		report("PBKDF2 48 keys, c=50000", e, 48 * 50000 / 1e3, "kiter/s");
		for (size_t i = 0; i < k.size(); i++)
			expect("PBKDF2", o[i], keys[i], true);
	}
}

/* one x86 core, no card */
static void host_bench(std::mt19937_64 &g)
{
	const size_t n = 64 << 20;
	const Bytes key = random_bytes(g, 32), iv = random_bytes(g, 16);
	Bytes p = random_bytes(g, n);
	const auto timed = [&](const char *name, double work, const char *unit, const std::function<void()> &f) {
		double best = 1e9;

		for (int i = 0; i < 3; i++) {
			const double t0 = now_s();

			f();
			best = std::min(best, now_s() - t0);
		}
		printf("x86, 1 thread: %-30s %7.1f %s\n", name, work / best, unit);
	};

	timed("ChaCha20, plain C", n / 1e6, "MB/s", [&] { ref_chacha20(key.data(), iv.data(), p.data(), n); });
	timed("AES-128-CTR, plain C T-tables", n / 1e6, "MB/s", [&] { ref_aes128_ctr(key.data(), iv.data(), p.data(), n); });
	if (ref_have_aesni()) {
		Bytes a = p, b = p;

		timed("AES-128-CTR, AES-NI", n / 1e6, "MB/s", [&] { ref_aes128_ctr_ni(key.data(), iv.data(), p.data(), n); });
		ref_aes128_ctr_ni(key.data(), iv.data(), a.data(), 1000003);
		ref_aes128_ctr(key.data(), iv.data(), b.data(), 1000003);
		expect("host: AES-NI against the plain C reference", a, b);
	}
	timed("SHA-256, plain C", n / 1e6, "MB/s", [&] {
		Bytes d(32);

		ref_sha256(p.data(), n, d.data());
		p[0] ^= d[0];
	});
	timed("PBKDF2-HMAC-SHA256, plain C", 200, "kiter/s", [&] {
		Bytes d(32);

		ref_pbkdf2(p.data(), 16, &p[16], 16, 200000, d.data(), 32);
		p[0] ^= d[0];
	});
}

int main(int argc, char **argv)
{
	const std::string mode = argc > 1 ? argv[1] : "";
	std::mt19937_64 g(argc > 3 ? strtoull(argv[3], nullptr, 0) : 1);

	if (!(mode == "host" || ((mode == "test" || mode == "bench") && argc > 2)))
		return fprintf(stderr, "crypto-test host | test|bench crypto_spu.elf [seed]\n"), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		if (mode == "host") {
			vectors(nullptr);
			host_bench(g);
		} else {
			Card c;

			if (mode == "test") {
				{
					Engine e(c, argv[2], 1);

					vectors(&e);
				}
				for (unsigned int s = 1; s <= 4; s *= 2) {
					Engine e(c, argv[2], s, s == 2 ? 65536 : 32 << 20);

					randomized(e, g);
				}
			} else {
				bench(c, argv[2], g);
			}
		}
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
	printf("%s\n", failures ? "FAILED" : "all ok");
	return failures ? 1 : 0;
}
