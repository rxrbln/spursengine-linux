// SPDX-License-Identifier: GPL-2.0
/*
 * D2Q9 lattice Boltzmann (BGK) on the SpursEngine, the grid in card
 * memory: checks against a double precision host solver, analytic flows
 * and the conservation of mass, then measures.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <algorithm>
#include <getopt.h>
#include "spehost.hpp"
#include "lbm.h"
#include "ref.hpp"

static const int cx[9] = { 0, 1, 0, -1, 0, 1, -1, -1, 1 }, cy[9] = { 0, 0, 1, 0, -1, 1, 1, -1, -1 };
static const double wi[9] = { 4 / 9., 1 / 9., 1 / 9., 1 / 9., 1 / 9., 1 / 36., 1 / 36., 1 / 36., 1 / 36. };
static const int opp[9] = { 0, 3, 4, 1, 2, 7, 8, 5, 6 };

struct Flow {
	size_t nx, ny;
	double tau, force;		/* along x */
	std::vector<uint32_t> solid;
	std::vector<double> f;		/* cell order, 9 per cell */

	Flow(size_t x, size_t y, double t, double g) : nx(x), ny(y), tau(t), force(g), solid(x * y), f(x * y * 9) {}
	void set(size_t x, size_t y, double u, double v)
	{
		for (int i = 0; i < 9; i++) {
			const double e = 3 * (cx[i] * u + cy[i] * v);

			f[(y * nx + x) * 9 + i] = wi[i] * (1 + e + e * e / 2 - 1.5 * (u * u + v * v));
		}
	}
	void macro(size_t k, double &rho, double &u, double &v) const
	{
		rho = u = v = 0;
		for (int i = 0; i < 9; i++)
			rho += f[k * 9 + i], u += f[k * 9 + i] * cx[i], v += f[k * 9 + i] * cy[i];
		u /= rho, v /= rho;
	}
	double mass() const
	{
		double s = 0;

		for (double v : f)
			s += v;
		return s;
	}
	/* double precision reference: gather, collide, cell by cell */
	void run(unsigned int steps)
	{
		std::vector<double> g(f.size());

		for (; steps; steps--, f.swap(g))
			for (size_t y = 0; y < ny; y++)
				for (size_t x = 0; x < nx; x++) {
					const size_t k = y * nx + x;
					double in[9], r = 0, u = 0, v = 0;

					for (int i = 0; i < 9; i++) {
						in[i] = f[((y + ny - cy[i]) % ny * nx + (x + nx - cx[i]) % nx) * 9 + i];
						r += in[i], u += cx[i] * in[i], v += cy[i] * in[i];
					}
					if (solid[k]) {
						for (int i = 0; i < 9; i++)
							g[k * 9 + i] = in[opp[i]];
						continue;
					}
					u = u / r + tau * force, v /= r;
					for (int i = 0; i < 9; i++) {
						const double e = 3 * (cx[i] * u + cy[i] * v);
						const double q = wi[i] * r * (1 + e + e * e / 2 - 1.5 * (u * u + v * v));

						g[k * 9 + i] = in[i] + (q - in[i]) / tau;
					}
				}
	}
	/* plane order, f - w, as the SPEs and ref_lbm want it */
	std::vector<float> planes() const
	{
		std::vector<float> p(f.size());

		for (size_t y = 0; y < ny; y++)
			for (int i = 0; i < 9; i++)
				for (size_t x = 0; x < nx; x++)
					p[(y * 9 + i) * nx + x] = f[(y * nx + x) * 9 + i] - wi[i];
		return p;
	}
	void from_planes(const std::vector<float> &p)
	{
		for (size_t y = 0; y < ny; y++)
			for (int i = 0; i < 9; i++)
				for (size_t x = 0; x < nx; x++)
					f[(y * nx + x) * 9 + i] = p[(y * 9 + i) * nx + x] + wi[i];
	}
};

struct Times { double upload, wall, busy, readback; };

static Times simulate(Card &c, Program &p, unsigned int nspe, const Flow &fl, std::vector<float> &f,
		      unsigned int steps, unsigned int k)
{
	const size_t bytes = f.size() * 4;
	Buf a(c, bytes), b(c, bytes), solid(c, fl.solid.size() * 4), sync(c, nspe * 128);
	Workers<lbm_job> w(p, nspe);
	std::vector<lbm_job> jobs(nspe);
	const std::vector<uint32_t> zero(nspe * 32);
	Times t;

	sync.write(zero.data(), nspe * 128);
	for (uint32_t i = 0; i < nspe; i++) {
		lbm_job &j = jobs[i];

		j = {};
		j.grid[0] = be((uint64_t)a.ea), j.grid[1] = be((uint64_t)b.ea);
		j.solid = be((uint64_t)solid.ea), j.sync = be((uint64_t)sync.ea);
		j.nx = be((uint32_t)fl.nx), j.ny = be((uint32_t)fl.ny);
		j.y0 = be((uint32_t)(fl.ny * i / nspe)), j.y1 = be((uint32_t)(fl.ny * (i + 1) / nspe));
		j.steps = be((uint32_t)steps), j.per_sweep = be((uint32_t)k);
		j.omega = be((float)(1 / fl.tau)), j.gx = be((float)(fl.tau * fl.force));
		j.self = be(i), j.nspe = be((uint32_t)nspe);
	}
	double t0 = now_s();

	write_floats(a, f.data(), f.size());
	solid.write(fl.solid.data(), fl.solid.size() * 4);	/* 0 or all ones: no byte order */
	t.upload = now_s() - t0;
	w.run(jobs, 110);
	t.wall = w.wall, t.busy = w.busy;
	t0 = now_s();
	read_floats((steps + k - 1) / k & 1 ? b : a, f.data(), f.size());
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

/* the same steps on the card and in double precision */
static bool compare(Card &c, Program &p, unsigned int nspe, unsigned int k, Flow &fl, unsigned int steps)
{
	std::vector<float> f = fl.planes();
	const double m0 = fl.mass();
	Flow card = fl, x86 = fl;
	std::vector<float> g = f, h(f.size());
	double dr = 0, du = 0, dx = 0, um = 0;

	simulate(c, p, nspe, fl, f, steps, k);
	card.from_planes(f);
	for (unsigned int s = 0; s < steps; s++, g.swap(h))
		ref_lbm(fl.nx, fl.ny, fl.nx, g.data(), h.data(), fl.solid.data(), 1 / fl.tau, fl.tau * fl.force, 0);
	x86.from_planes(g);
	fl.run(steps);
	for (size_t i = 0; i < fl.nx * fl.ny; i++) {
		double r[3], u[3], v[3];

		fl.macro(i, r[0], u[0], v[0]);
		card.macro(i, r[1], u[1], v[1]);
		x86.macro(i, r[2], u[2], v[2]);
		if (fl.solid[i])
			continue;
		um = fmax(um, hypot(u[0], v[0]));
		dr = std::isnan(r[1]) ? NAN : fmax(dr, fabs(r[0] - r[1]));
		du = std::isnan(u[1] + v[1]) ? NAN : fmax(du, hypot(u[0] - u[1], v[0] - v[1]));
		dx = fmax(dx, hypot(u[0] - u[2], v[0] - v[2]));
	}
	printf("%zux%zu, %u steps, %u per sweep, %u SPEs, against double precision (largest velocity %.3g):\n",
	       fl.nx, fl.ny, steps, k, nspe, um);
	bool ok = expect("largest density error", dr, 2e-5);

	ok &= expect("largest velocity error / largest velocity", du / um, 5e-4);
	printf("  %-46s %.3g\n", "(the same of the float code on x86)", dx / um);
	ok &= expect("relative change of the total mass", fabs(card.mass() / m0 - 1), 1e-7);
	fl = card;
	return ok;
}

static void vortices(Flow &fl, double u0)
{
	for (size_t y = 0; y < fl.ny; y++)
		for (size_t x = 0; x < fl.nx; x++) {
			const double kx = 2 * M_PI * x / fl.nx, ky = 2 * M_PI * y / fl.ny;

			fl.set(x, y, u0 * sin(kx) * cos(ky), -u0 * fl.ny / fl.nx * cos(kx) * sin(ky));
		}
}

/* channel with a cylinder, walls in the first and last row */
static void channel(Flow &fl, double radius, double u)
{
	for (size_t y = 0; y < fl.ny; y++)
		for (size_t x = 0; x < fl.nx; x++) {
			const double d = hypot(x - fl.nx / 4.0, y - fl.ny / 2.0 - 0.5);

			fl.set(x, y, u, 0);
			if (!y || y == fl.ny - 1 || d < radius)
				fl.solid[y * fl.nx + x] = ~0u;
		}
}

static bool checks(Card &c, Program &p)
{
	bool ok = true;

	{	/* Taylor-Green vortices decay with exp(-2 nu k^2 t) */
		Flow fl(128, 128, 0.8, 0);
		const double nu = (fl.tau - 0.5) / 3, q = 2 * M_PI / 128, u0 = 0.02;
		const unsigned int steps = 500;
		double e = 0, e0 = 0;

		vortices(fl, u0);
		for (int pass = 0; pass < 2; pass++) {
			double &s = pass ? e : e0;

			for (size_t i = 0; i < fl.nx * fl.ny; i++) {
				double r, u, v;

				fl.macro(i, r, u, v);
				s += u * u + v * v;
			}
			if (!pass)
				ok &= compare(c, p, 4, 4, fl, steps);
		}
		ok &= expect("energy decay against theory", fabs(e / e0 / exp(-4 * nu * q * q * steps) - 1), 2e-3);
	}
	{	/* steady channel flow: a parabola between the walls at 0.5 and ny - 1.5 */
		Flow fl(32, 34, 1, 1e-5);
		const double nu = 1 / 6., h = fl.ny - 2;
		double e = 0;

		channel(fl, 0, 0);
		ok &= compare(c, p, 4, 3, fl, 12001);
		for (size_t y = 1; y < fl.ny - 1; y++) {
			double r, u, v;

			fl.macro(y * fl.nx, r, u, v);
			e = fmax(e, fabs(u + fl.force / 2 - fl.force / (2 * nu) * (y - 0.5) * (h - (y - 0.5))));
		}
		ok &= expect("Poiseuille profile, error / peak velocity", e / (fl.force / (8 * nu) * h * h), 3e-3);
	}
	for (unsigned int k = 1; k <= LBM_KMAX; k++) {	/* several strips, uneven shares */
		Flow fl(608, 101, 0.55, 1e-6);

		channel(fl, 12, 0.05);
		ok &= compare(c, p, k == 2 ? 3 : k == 1 ? 2 : 4, k, fl, 301);
	}
	return ok;
}

static void picture(const char *name, const Flow &fl)
{
	FILE *o = fopen(name, "wb");
	double max = 1e-12;
	std::vector<double> s(fl.nx * fl.ny);

	if (!o)
		throw std::runtime_error(name);
	for (size_t i = 0; i < s.size(); i++) {
		double r, u, v;

		fl.macro(i, r, u, v);
		s[i] = fl.solid[i] ? 0 : hypot(u, v);
		max = fmax(max, s[i]);
	}
	fprintf(o, "P5\n%zu %zu\n255\n", fl.nx, fl.ny);
	for (size_t i = 0; i < s.size(); i++)
		fputc(fl.solid[i] ? 0 : 40 + (int)(215 * s[i] / max), o);
	if (fclose(o))
		throw std::runtime_error(name);
}

static bool bench(Card &c, Program &p, size_t nx, size_t ny, unsigned int steps, const char *pgm)
{
	Flow fl(nx, ny, 0.55, 1e-7);
	std::vector<float> one, f0;
	double best = 1e9;
	bool ok = true;

	channel(fl, ny / 10.0, 0.05);
	f0 = fl.planes();
	printf("%zux%zu cells (%.1f MB per grid), %u steps\n", nx, ny, nx * ny * 36e-6, steps);
	printf("steps/sweep  SPEs  upload s  compute s  SPE s   readback s  Mcells/s  scaling\n");
	for (unsigned int k = 1; k <= LBM_KMAX; k *= 2) {
		double t1 = 0;

		for (unsigned int nspe = 1; nspe <= 4; nspe *= 2) {
			std::vector<float> f = f0;
			const Times t = simulate(c, p, nspe, fl, f, steps, k);

			if (one.empty())
				one = f;
			if (nspe == 1)
				t1 = t.wall;
			ok &= f == one;
			printf("%11u  %4u  %8.4f  %9.4f  %6.3f  %10.4f  %8.1f  %.2f\n", k, nspe, t.upload, t.wall,
			       t.busy, t.readback, (double)nx * ny * steps / t.wall / 1e6, t1 / t.wall);
		}
	}
	printf("same result for every split and sweep length: %s\n", ok ? "yes" : "NO");
	if (pgm) {
		fl.from_planes(one);
		picture(pgm, fl);
	}

	/* other row lengths than the grid: powers of two would collide in the x86 caches */
	const size_t stride = nx + 32;
	std::vector<float> a(stride * ny * 9), b(a.size());

	for (size_t y = 0; y < ny * 9; y++)
		std::copy_n(&f0[y * nx], nx, &a[y * stride]);
	for (int i = 0; i < 10; i++) {
		const double t0 = now_s();

		ref_lbm(nx, ny, stride, a.data(), b.data(), fl.solid.data(), 1 / fl.tau, fl.tau * fl.force, 0);
		best = fmin(best, now_s() - t0);
		a.swap(b);
	}
	printf("x86, one core (best of 10 steps): %.1f Mcells/s\n", nx * ny / best / 1e6);
	return ok;
}

int main(int argc, char **argv)
{
	size_t nx = 1024, ny = 1024;
	unsigned int steps = 100;
	const char *pgm = nullptr;
	bool only = false;
	int o;

	while ((o = getopt(argc, argv, "x:y:s:o:b")) != -1)
		switch (o) {
		case 'x': nx = strtoull(optarg, nullptr, 0); break;
		case 'y': ny = strtoull(optarg, nullptr, 0); break;
		case 's': steps = strtoul(optarg, nullptr, 0); break;
		case 'o': pgm = optarg; break;
		case 'b': only = true; break;
		default: nx = 0;
		}
	if (optind != argc - 1 || !nx || nx % LBM_GRAIN || !ny || !steps)
		return fprintf(stderr, "lbm [-x width, multiple of %d] [-y height] [-s steps] [-o velocity.pgm] "
			       "[-b: no checks] lbm_spu.elf\n", LBM_GRAIN), 2;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		Card c;
		Program p(c, argv[optind]);
		bool ok = only || checks(c, p);

		ok &= bench(c, p, nx, ny, steps, pgm);
		printf("%s\n", ok ? "PASS" : "FAIL");
		return !ok;
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
}
