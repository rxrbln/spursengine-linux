// SPDX-License-Identifier: GPL-2.0
/*
 * The PS3 tree's spe-offload and spe-wave SPU programs, unmodified.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <cmath>
#include "ps3spe.hpp"
#include "spe_offload.h"
#include "spe_wave.h"

static uint32_t be32(uint32_t v) { return __builtin_bswap32(v); }
static uint64_t be64(uint64_t v) { return __builtin_bswap64(v); }
static float bef(float f)
{
	uint32_t v;

	memcpy(&v, &f, 4);
	v = be32(v);
	memcpy(&f, &v, 4);
	return f;
}

static int offload(Card &c, const char *elf)
{
	const uint32_t bytes = 1 << 20, seed = 0x1234;
	Program p(c, elf);
	Buf job(c, 128), data(c, bytes), sem(c, 128);
	struct spe_offload_job j = {};
	std::vector<uint32_t> out(bytes / 4);
	uint32_t zero[32] = {}, bad = 0;

	j.data_ea = be64(data.ea);
	j.sem_ea = be64(sem.ea);
	j.bytes = be32(bytes);
	j.seed = be32(seed);
	j.release = be32(0xcafe0001);
	job.write(&j, sizeof(j));
	sem.write(zero, sizeof(zero));

	Spe spe(p);
	uint32_t w, st, n;
	const int ret = spe.mbox_read_raw(0, &w, 1, st, n);

	printf("offload: mailbox status op: rc %d, status %08x\n", ret, st);
	spe.send_ea(job.ea);
	const struct spurs_stop s = spe.wait();

	data.read(out.data(), bytes);
	sem.read(zero, sizeof(zero));
	for (uint32_t i = 0; i < bytes / 4; i++)
		bad += be32(out[i]) != spe_offload_value(seed, i);
	printf("offload: stop reason %u status %08x, %u of %u words wrong, semaphore %08x\n",
	       s.reason, s.spu_status, bad, bytes / 4, be32(zero[0]));
	return bad || s.reason != SP3_STOP_APP_EXIT || be32(zero[0]) != 0xcafe0001;
}

/* height at a grid vertex in double precision */
static double wave_h(const struct spe_wave_job &j, double x, double z)
{
	const double dx = x - j.rx, dz = z - j.rz, r2 = dx * dx + dz * dz + 1e-4;
	double h = 0;

	for (int w = 0; w < SPE_WAVE_WAVES; w++)
		h += j.wave[w].amp * sin(j.wave[w].kx * x + j.wave[w].kz * z + j.wave[w].phase);
	return h + j.ramp * sin(j.rk * sqrt(r2) - j.rphase) / (1 + j.ratt * r2);
}

static int wave(Card &c, const char *elf, unsigned int nspe)
{
	const unsigned int n = 1024, frames = 50;
	Program p(c, elf);
	Buf h(c, n * n * 4), sx(c, n * n * 4), sz(c, n * n * 4), jobs(c, nspe * sizeof(spe_wave_job));
	struct spe_wave_job j = {};
	std::vector<float> out(n * n);
	std::vector<Spe *> spe;
	double max = 0;

	j.x0 = -4;
	j.step = 8.0f / n;
	for (int w = 0; w < SPE_WAVE_WAVES; w++)
		j.wave[w] = { 0.7f + w, 1.1f - 0.6f * w, 0.1f / (w + 1), 0.3f * w };
	j.rx = 0.5f, j.rz = -0.25f, j.rk = 6, j.ramp = 0.2f, j.rphase = 1, j.ratt = 0.4f;
	for (unsigned int i = 0; i < nspe; i++) {
		struct spe_wave_job b = j;
		uint32_t *const w0 = (uint32_t *)&b.x0;

		b.ea_h = be64(h.ea), b.ea_sx = be64(sx.ea), b.ea_sz = be64(sz.ea);
		b.n = be32(n), b.rows = be32(n / nspe), b.row0 = be32(i * (n / nspe)), b.frame = be32(100 + i);
		for (uint32_t *w = w0; w < (uint32_t *)(&b + 1); w++)
			*w = be32(*w);
		jobs.write(&b, sizeof(b), i * sizeof(b));
		spe.push_back(new Spe(p));
	}
	const double t0 = now_s();
	int bad = 0;

	for (unsigned int f = 0; f < frames; f++) {
		for (unsigned int i = 0; i < nspe; i++)
			spe[i]->send_ea(jobs.ea + i * sizeof(j));
		for (unsigned int i = 0; i < nspe; i++)
			bad += spe[i]->recv() != 100 + i;
	}
	const double t = now_s() - t0;

	for (auto *s : spe) {
		s->send_ea(0);
		bad += s->wait().reason != SP3_STOP_APP_EXIT;
		delete s;
	}
	h.read(out.data(), n * n * 4);
	for (unsigned int y = 0; y < n; y++)
		for (unsigned int x = 0; x < n; x++)
			max = fmax(max, fabs(bef(out[y * n + x]) - wave_h(j, j.x0 + j.step * x, j.x0 + j.step * y)));
	printf("wave: %u SPEs, %u frames of %ux%u, %.1f frames/s, %.1f Mvertices/s, max height error %.2g, %d protocol errors\n",
	       nspe, frames, n, n, frames / t, frames / t * n * n / 1e6, max, bad);
	return bad || !(max < 1e-3);
}

int main(int argc, char **argv)
{
	int ret = 0;

	if (argc != 3)
		return fprintf(stderr, "mbox-test spu_offload.elf spu_wave.elf\n"), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		Card c;

		ret |= offload(c, argv[1]);
		for (unsigned int n = 1; n <= 4; n *= 2)
			ret |= wave(c, argv[2], n);
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
	return ret;
}
