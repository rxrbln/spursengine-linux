// SPDX-License-Identifier: GPL-2.0
/*
 * Single precision on the SPEs compared bit by bit with a model in double
 * precision: truncation, no denormals, no NaN or infinity (exponent 255 is
 * an ordinary one), overflow to the largest number.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include "math.hpp"

static const char *const OPS[] = { "a + b", "a - b", "a * b", "a * b + c", "a / b", "a > b" };

/* value of SPE bits */
static double val(uint32_t u)
{
	const int e = u >> 23 & 255;
	const double v = e ? ldexp((u & 0x7fffff) | 0x800000, e - 150) : 0;

	return u >> 31 ? -v : v;
}

/* SPE bits of s + err, err below half an ulp of the double s, truncated */
static uint32_t enc(double s, double err)
{
	const uint32_t sign = s < 0 ? 0x80000000 : 0;
	double m = fabs(s);

	if (err && (err < 0) != (s < 0))
		m = nextafter(m, 0);
	if (m < 0x1p-126)
		return 0;
	if (m >= 0x1p129)
		return sign | 0x7fffffff;
	const int e = ilogb(m);

	return sign | (uint32_t)(e + 127) << 23 | ((uint32_t)ldexp(m, 23 - e) & 0x7fffff);
}

/* a + b exactly as s + err (Knuth) */
static uint32_t sum(double a, double b)
{
	const double s = a + b, v = s - a;

	return enc(s, (a - (s - v)) + (b - v));
}

static uint32_t model(int op, uint32_t a, uint32_t b, uint32_t c)
{
	switch (op) {
	case RND_ADD: return sum(val(a), val(b));
	case RND_SUB: return sum(val(a), -val(b));
	case RND_MUL: return enc(val(a) * val(b), 0);
	case RND_FMA: return sum(val(a) * val(b), val(c));
	case RND_DIV: return enc(val(a) / val(b), 0);
	default: return val(a) > val(b) ? ~0u : 0;
	}
}

static void ops(Team<round_job> &team, const std::vector<uint32_t> &in, std::vector<uint32_t> &out)
{
	const uint32_t n = in.size() / 12;
	std::vector<uint32_t> t(in.size());
	Buf bi(team.c, in.size() * 4), bo(team.c, n * RND_OPS * 16);
	round_job j = {};

	swap32(t.data(), in.data(), t.size());
	bi.write(t.data(), t.size() * 4);
	j.in = bi.ea, j.out = bo.ea, j.n = n;
	team.run(1, j, [](round_job &, unsigned int) {});
	t.resize(n * RND_OPS * 4);
	out.resize(t.size());
	bo.read(t.data(), t.size() * 4);
	swap32(out.data(), t.data(), t.size());
}

/*
 * exponents lo..hi; near: those of b and c close to that of a. Only the
 * division may differ, by div_limit units: its residual can underflow.
 */
static int sweep(Team<round_job> &team, const char *name, uint32_t n, int lo, int hi, bool near, uint32_t div_limit)
{
	std::mt19937 g(lo + hi + near);
	std::vector<uint32_t> in(12 * n), out;
	uint32_t bad = 0;

	for (uint32_t i = 0; i < 12 * n; i++) {
		int e = lo + g() % (hi - lo + 1);

		if (near && i % 12 >= 4)
			e = std::min(255, std::max(0, (int)(in[i - 4] >> 23 & 255) + (int)(g() % 5) - 2));
		in[i] = (g() & 0x807fffff) | (uint32_t)e << 23;
	}
	ops(team, in, out);
	printf("%s, %u operand sets:", name, 4 * n);
	for (int op = 0; op < RND_OPS; op++) {
		uint32_t diff = 0, max = 0;
		double bias = 0;
		uint32_t nb = 0;

		for (uint32_t i = 0; i < 4 * n; i++) {
			const uint32_t *p = &in[i / 4 * 12 + i % 4], r = out[(i / 4 * RND_OPS + op) * 4 + i % 4];
			const uint32_t m = model(op, p[0], p[4], p[8]);

			if (op == RND_DIV && (!val(p[4]) || (p[4] >> 23 & 255) > 250))
				continue;
			if (r != m) {
				diff++;
				max = std::max(max, r > m ? r - m : m - r);
			}
			if (op == RND_MUL && (r >> 23 & 255) && (r << 1) < 0xfffffffeu) {
				bias += (fabs(val(r)) - fabs(val(p[0]) * val(p[4]))) / ldexp(1, (int)(r >> 23 & 255) - 150);
				nb++;
			}
		}
		printf(" %s: %u", OPS[op], diff);
		if (diff)
			printf(" (by up to %u)", max);
		if (op == RND_MUL && nb)
			printf(" (mean error %.3f ulp)", bias / nb);
		bad += op != RND_DIV ? diff : max > div_limit;
	}
	printf(" differ from the model\n");
	return bad;
}

static int specials(Team<round_job> &team)
{
	static const struct { uint32_t a, b, c; int op; const char *what; } t[] = {
		{ 0x3f800000, 0x33ffffff, 0, RND_ADD, "1 + almost 2^-23 (IEEE rounds up to 3f800001)" },
		{ 0x3f800000, 0xb2800000, 0, RND_ADD, "1 - 2^-26 (IEEE: 3f800000)" },
		{ 0x7f7fffff, 0x7f7fffff, 0, RND_ADD, "FLT_MAX + FLT_MAX (IEEE: infinity)" },
		{ 0x7f800000, 0x3f800000, 0, RND_MUL, "IEEE infinity * 1, a number here" },
		{ 0x7f800000, 0x7f800000, 0, RND_SUB, "IEEE infinity - infinity (IEEE: NaN)" },
		{ 0x7fffffff, 0x40000000, 0, RND_MUL, "largest number * 2: saturates" },
		{ 0x7fc00000, 0x7fc00000, 0, RND_SUB, "IEEE NaN - NaN" },
		{ 0x7fc00000, 0x3f800000, 0, RND_CGT, "IEEE NaN > 1 (IEEE: false)" },
		{ 0x00400000, 0x3f800000, 0, RND_MUL, "denormal * 1 (IEEE: 00400000)" },
		{ 0x00800000, 0x3f000000, 0, RND_MUL, "FLT_MIN / 2 (IEEE: denormal)" },
		{ 0x80000000, 0x80000000, 0, RND_ADD, "-0 + -0 (IEEE: 80000000)" },
		{ 0x3f800000, 0x00000000, 0, RND_DIV, "1 / 0 by estimate and Newton (IEEE: infinity)" },
	};
	std::vector<uint32_t> in, out;

	for (auto &x : t)
		for (uint32_t w : { x.a, x.b, x.c })
			in.insert(in.end(), 4, w);
	ops(team, in, out);
	int bad = 0;

	for (size_t i = 0; i < sizeof(t) / sizeof(*t); i++) {
		const uint32_t r = out[(i * RND_OPS + t[i].op) * 4];

		printf("%08x, %08x: %s = %08x: %s\n", t[i].a, t[i].b, OPS[t[i].op], r, t[i].what);
		bad += t[i].op != RND_DIV && r != model(t[i].op, t[i].a, t[i].b, t[i].c);
	}
	return bad;
}

static int card(Card &c, const std::string &elf)
{
	Team<round_job> team(c, elf, 1);
	int bad = specials(team);

	bad += sweep(team, "exponents 2^-20..2^20", 100000, 107, 147, false, 0);
	bad += sweep(team, "close exponents", 100000, 100, 150, true, 0);
	bad += sweep(team, "all bit patterns", 100000, 0, 255, false, ~0u);
	return bad;
}

int main(int argc, char **argv)
{
	return math_main(argc, argv, "round.elf", [] { return printf("no host baseline\n"), 0; }, card);
}
