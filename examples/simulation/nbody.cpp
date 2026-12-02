// SPDX-License-Identifier: GPL-2.0
/*
 * All-pairs n-body on the SpursEngine: checks forces, trajectory and
 * energy against double precision host code, then measures.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <random>
#include <getopt.h>
#include "spehost.hpp"
#include "nbody.h"
#include "ref.hpp"

struct Body { float x, y, z, m; };
struct Sim {
	size_t n, padded;
	float eps2;
	std::vector<Body> pos, vel;
};

/* Plummer sphere, G = M = 1, cut at radius 10, centre of mass at rest */
static Sim plummer(size_t n, float eps, unsigned int seed)
{
	std::mt19937 gen(seed);
	std::uniform_real_distribution<double> u(1e-6, 1);
	Sim s = { n, (n + NBODY_GRAIN - 1) / NBODY_GRAIN * NBODY_GRAIN, eps * eps, {}, {} };
	double cp[3] = {}, cv[3] = {};
	auto dir = [&](double r, Body &b) {
		const double c = 2 * u(gen) - 1, p = 2 * M_PI * u(gen), q = r * sqrt(1 - c * c);

		b.x = q * cos(p), b.y = q * sin(p), b.z = r * c;
	};

	s.pos.resize(s.padded), s.vel.resize(s.padded);	/* the padding has no mass */
	for (size_t i = 0; i < n; i++) {
		double r, q, g;

		do
			r = 1 / sqrt(pow(u(gen), -2.0 / 3) - 1);
		while (r > 10);
		do
			q = u(gen), g = 0.1 * u(gen);
		while (g > q * q * pow(1 - q * q, 3.5));
		dir(r, s.pos[i]);
		dir(q * M_SQRT2 * pow(1 + r * r, -0.25), s.vel[i]);
		s.pos[i].m = 1.0f / n;
		cp[0] += s.pos[i].x, cp[1] += s.pos[i].y, cp[2] += s.pos[i].z;
		cv[0] += s.vel[i].x, cv[1] += s.vel[i].y, cv[2] += s.vel[i].z;
	}
	for (size_t i = 0; i < n; i++) {
		s.pos[i].x -= cp[0] / n, s.pos[i].y -= cp[1] / n, s.pos[i].z -= cp[2] / n;
		s.vel[i].x -= cv[0] / n, s.vel[i].y -= cv[1] / n, s.vel[i].z -= cv[2] / n;
	}
	return s;
}

/* double precision reference */
struct Ref {
	size_t n;
	double eps2;
	std::vector<double> x[3], v[3], a[3], m;

	Ref(const Sim &s) : n(s.n), eps2(s.eps2), m(s.n)
	{
		for (int k = 0; k < 3; k++) {
			x[k].resize(n), v[k].resize(n), a[k].resize(n);
			for (size_t i = 0; i < n; i++)
				x[k][i] = (&s.pos[i].x)[k], v[k][i] = (&s.vel[i].x)[k];
		}
		for (size_t i = 0; i < n; i++)
			m[i] = s.pos[i].m;
	}
	double forces()	/* returns the potential energy */
	{
		double pot = 0;

		for (size_t i = 0; i < n; i++) {
			double s[3] = {}, p = 0;

			for (size_t j = 0; j < n; j++) {
				const double d[3] = { x[0][j] - x[0][i], x[1][j] - x[1][i], x[2][j] - x[2][i] };
				const double r2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] + eps2;
				const double r1 = 1 / sqrt(r2), k = m[j] * r1 / r2;

				s[0] += k * d[0], s[1] += k * d[1], s[2] += k * d[2];
				p += j == i ? 0 : m[j] * r1;
			}
			for (int k = 0; k < 3; k++)
				a[k][i] = s[k];
			pot -= 0.5 * m[i] * p;
		}
		return pot;
	}
	double energy()
	{
		double e = forces();

		for (size_t i = 0; i < n; i++)
			e += 0.5 * m[i] * (v[0][i] * v[0][i] + v[1][i] * v[1][i] + v[2][i] * v[2][i]);
		return e;
	}
	void leapfrog(unsigned int steps, double dt)
	{
		forces();
		for (unsigned int s = 0; s < steps; s++) {
			for (int k = 0; k < 3; k++)
				for (size_t i = 0; i < n; i++)
					v[k][i] += a[k][i] * dt / 2, x[k][i] += v[k][i] * dt;
			forces();
			for (int k = 0; k < 3; k++)
				for (size_t i = 0; i < n; i++)
					v[k][i] += a[k][i] * dt / 2;
		}
	}
};

struct Times { double upload, wall, busy, readback; };

static Times simulate(Card &c, Program &p, unsigned int nspe, Sim &s, unsigned int steps, float dt)
{
	const size_t bytes = s.padded * sizeof(Body);
	Buf a(c, bytes), b(c, bytes), v(c, bytes), sync(c, nspe * 128);
	Workers<nbody_job> w(p, nspe);
	std::vector<nbody_job> jobs(nspe);
	const std::vector<uint32_t> zero(nspe * 32);
	const uint32_t grains = s.padded / NBODY_GRAIN;
	Times t;

	sync.write(zero.data(), nspe * 128);
	for (uint32_t i = 0; i < nspe; i++) {
		nbody_job &j = jobs[i];
		const uint32_t g0 = (uint64_t)grains * i / nspe, g1 = (uint64_t)grains * (i + 1) / nspe;

		j = {};
		j.pos[0] = be((uint64_t)a.ea), j.pos[1] = be((uint64_t)b.ea);
		j.vel = be((uint64_t)v.ea), j.sync = be((uint64_t)sync.ea);
		j.n = be((uint32_t)s.padded);
		j.first = be(g0 * NBODY_GRAIN), j.count = be((g1 - g0) * NBODY_GRAIN);
		j.steps = be((uint32_t)steps), j.dt = be(dt), j.eps2 = be(s.eps2);
		j.self = be(i), j.nspe = be((uint32_t)nspe);
	}
	double t0 = now_s();

	write_floats(a, &s.pos[0].x, s.padded * 4);
	write_floats(v, &s.vel[0].x, s.padded * 4);
	t.upload = now_s() - t0;
	w.run(jobs, 110);
	t.wall = w.wall, t.busy = w.busy;
	t0 = now_s();
	read_floats(steps & 1 ? b : a, &s.pos[0].x, s.padded * 4);
	read_floats(v, &s.vel[0].x, s.padded * 4);
	t.readback = now_s() - t0;
	w.finish();
	return t;
}

static bool expect(const char *what, double v, double limit)
{
	const bool ok = v <= limit;	/* false for a NaN */

	printf("  %-46s %.3g (limit %g) %s\n", what, v, limit, ok ? "ok" : "FAILED");
	return ok;
}

static bool check_forces(Card &c, Program &p, unsigned int nspe, size_t n, float eps)
{
	Sim s = plummer(n, eps, 1);
	Ref r(s);
	double max = 0, sum = 0;

	for (auto &v : s.vel)
		v = {};
	/* no drift and half a kick of dt 2: the velocities are the accelerations */
	simulate(c, p, nspe, s, 0, 2);
	r.forces();
	for (size_t i = 0; i < n; i++) {
		double d = 0, a = 0;

		for (int k = 0; k < 3; k++) {
			d += pow((&s.vel[i].x)[k] - r.a[k][i], 2);
			a += pow(r.a[k][i], 2);
		}
		/* a lone particle has no force */
		const double e = n > 1 ? sqrt(d / a) : sqrt(d);

		max = fmax(max, e), sum += e * e;
		if (std::isnan(e))
			max = NAN;
	}
	printf("forces of %zu particles on %u SPEs, against double precision:\n", n, nspe);
	const bool a = expect("largest relative error", max, 2e-5);

	return expect("RMS relative error", sqrt(sum / n), 3e-6) && a;
}

static bool check_run(Card &c, Program &p, unsigned int nspe, size_t n, float eps, unsigned int steps, float dt)
{
	Sim s = plummer(n, eps, 2);
	Ref r(s);
	const double e0 = r.energy();
	double d = 0, mom[3] = {};

	simulate(c, p, nspe, s, steps, dt);
	r.leapfrog(steps, dt);

	Ref q(s);
	const double e1 = q.energy(), e2 = r.energy();

	for (size_t i = 0; i < n; i++) {
		double t = 0;

		for (int k = 0; k < 3; k++) {
			t += pow(q.x[k][i] - r.x[k][i], 2);
			mom[k] += q.m[i] * q.v[k][i];
		}
		d += t;
	}
	printf("%zu particles, %u leapfrog steps of %g on %u SPEs (energy %.6f, host drift %.2g):\n", n, steps,
	       dt, nspe, e0, fabs(e2 / e0 - 1));
	bool ok = expect("relative energy drift", fabs(e1 / e0 - 1), 1e-4);

	ok &= expect("energy difference to the host's run", fabs(e1 / e2 - 1), 1e-5);
	ok &= expect("RMS position difference to the host's run", sqrt(d / n), 1e-4);
	return expect("total momentum", sqrt(mom[0] * mom[0] + mom[1] * mom[1] + mom[2] * mom[2]), 1e-5) && ok;
}

static bool bench(Card &c, Program &p, size_t n, float eps, unsigned int steps, float dt)
{
	const Sim s0 = plummer(n, eps, 3);
	std::vector<float> f[7];
	Sim one = s0;
	double t1 = 0, best = 1e9;
	bool ok = true;

	printf("%zu particles, %u steps (%u force evaluations)\n", n, steps, steps + 1);
	printf("SPEs  upload s  compute s  SPE s   readback s  Minteractions/s  scaling\n");
	for (unsigned int nspe = 1; nspe <= 4; nspe *= 2) {
		Sim s = s0;
		const Times t = simulate(c, p, nspe, s, steps, dt);

		if (nspe == 1)
			one = s, t1 = t.wall;
		/* the sums do not depend on the split */
		ok &= !memcmp(one.pos.data(), s.pos.data(), s.padded * sizeof(Body)) &&
		      !memcmp(one.vel.data(), s.vel.data(), s.padded * sizeof(Body));
		printf("%4u  %8.4f  %9.4f  %6.3f  %10.4f  %15.1f  %.2f\n", nspe, t.upload, t.wall, t.busy,
		       t.readback, (double)n * n * (steps + 1) / t.wall / 1e6, t1 / t.wall);
	}
	printf("same result on 1, 2 and 4 SPEs: %s\n", ok ? "yes" : "NO");

	for (auto &v : f)
		v.resize(n);
	for (size_t i = 0; i < n; i++)
		f[0][i] = s0.pos[i].x, f[1][i] = s0.pos[i].y, f[2][i] = s0.pos[i].z, f[3][i] = s0.pos[i].m;
	for (int k = 0; k < 5; k++) {
		const double t0 = now_s();

		ref_forces(n, f[0].data(), f[1].data(), f[2].data(), f[3].data(), s0.eps2, f[4].data(),
			   f[5].data(), f[6].data());
		best = fmin(best, now_s() - t0);
	}
	printf("x86, one core (best of 5): %.1f Minteractions/s\n", (double)n * n / best / 1e6);
	return ok;
}

int main(int argc, char **argv)
{
	size_t n = 16384;
	unsigned int steps = 10;
	float eps = 0.05f;
	bool only = false;
	int o;

	while ((o = getopt(argc, argv, "n:s:e:b")) != -1)
		switch (o) {
		case 'n': n = strtoull(optarg, nullptr, 0); break;
		case 's': steps = strtoul(optarg, nullptr, 0); break;
		case 'e': eps = strtof(optarg, nullptr); break;
		case 'b': only = true; break;
		default: n = 0;
		}
	if (optind != argc - 1 || !n || !(eps > 0))
		return fprintf(stderr, "nbody [-n particles] [-s steps] [-e softening] [-b: no checks] nbody_spu.elf\n"), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		Card c;
		Program p(c, argv[optind]);
		bool ok = true;

		if (!only) {
			for (size_t k : { (size_t)1, (size_t)7, (size_t)33, (size_t)1025, n })
				ok &= check_forces(c, p, 4, k, eps);
			ok &= check_run(c, p, 4, 1500, eps, 200, 1.0f / 128);
		}
		ok &= bench(c, p, n, eps, steps, 1.0f / 128);
		printf("%s\n", ok ? "PASS" : "FAIL");
		return !ok;
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
}
