// SPDX-License-Identifier: GPL-2.0
/*
 * Surround audio on the SpursEngine: moving sources or the channels of a
 * WAV file to binaural stereo, or moving sources to 5.1, checked against
 * direct time domain code in double precision on the host.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <algorithm>
#include <complex>
#include <getopt.h>
#include "spehost.hpp"
#include "surround.h"
#include "head.hpp"
#include "ref.hpp"
#include "wav.hpp"

enum { B = SUR_BLOCK, N = SUR_FFT };
typedef std::vector<float> Floats;

/* what the voices play and where they are, at the block boundaries */
struct Scene {
	struct Voice { size_t sound, start; double az, speed, phase; };
	unsigned int rate = 48000, dirs = 72;
	std::vector<Floats> sounds;	/* whole blocks, looped */
	std::vector<Voice> voices;
	double level = 1;
	bool fixed = false;		/* constant gain, dir = voice.phase */

	uint32_t dir(size_t v, int64_t block) const
	{
		const Voice &s = voices[v];

		if (fixed)
			return s.phase;

		const double a = remainder(s.az + s.speed * fmax(block, 0) * B / rate, 360);

		return (uint32_t)(lround(a / 360 * dirs) + dirs) % dirs;
	}
	float gain(size_t v, int64_t block) const
	{
		return fixed ? level : level * (0.7 + 0.3 * sin(voices[v].phase + block * 0.05));
	}
	/* 5.1 channel gains: equal power between the two speakers around the source (ITU-R BS.775) */
	void pan(size_t v, int64_t block, float *g) const
	{
		static const struct { double az; int ch; } sp[6] = {
			{ -110, 5 }, { -30, 1 }, { 0, 2 }, { 30, 0 }, { 110, 4 }, { 250, 5 } };
		const Voice &s = voices[v];
		double a = remainder(s.az + s.speed * block * B / rate, 360);
		const double l = gain(v, block);

		std::fill_n(g, SUR_PAN, 0.f);
		if (a < -110)
			a += 360;
		for (int i = 0; i < 5; i++)
			if (a >= sp[i].az && a <= sp[i + 1].az) {
				const double t = (a - sp[i].az) / (sp[i + 1].az - sp[i].az) * M_PI / 2;

				g[sp[i].ch] = l * cos(t);
				g[sp[i + 1].ch] = l * sin(t);
				break;
			}
		g[3] = l * 0.25;
	}
	const float *input(size_t v, int64_t block) const
	{
		const Floats &s = sounds[voices[v].sound];

		return &s[(voices[v].start + block) % (s.size() / B) * B];
	}
};

/* tones, noise bursts and plucks, about a second each */
static Scene moving(size_t voices, double speed, unsigned int dirs)
{
	const unsigned int blocks = 96, n = 16;
	Scene s;
	std::mt19937 gen(5);
	std::uniform_real_distribution<double> u(0, 1);

	s.dirs = dirs;
	s.level = 0.5 / sqrt(voices);
	for (unsigned int k = 0; k < n; k++) {
		Floats f(blocks * B);
		const double hz = 110 * pow(2, k / 4.0);

		for (size_t i = 0; i < f.size(); i++) {
			const double t = (double)i / s.rate, e = exp(-6 * fmod(t * (1 + k % 3), 1));

			f[i] = k % 4 == 3 ? e * (2 * u(gen) - 1)
					  : e * 0.6 * (sin(2 * M_PI * hz * t) + 0.5 * sin(4 * M_PI * hz * t));
		}
		s.sounds.push_back(f);
	}
	for (size_t i = 0; i < voices; i++)
		s.voices.push_back({ i % n, i * 7 % blocks, 360 * u(gen), speed * (i & 1 ? 1 : -1) * (0.75 + 0.5 * u(gen)),
				     6.28 * u(gen) });
	return s;
}

static void fft(std::vector<std::complex<double>> &a)
{
	const size_t n = a.size();

	if (n == 1)
		return;

	std::vector<std::complex<double>> e(n / 2), o(n / 2);

	for (size_t i = 0; i < n / 2; i++)
		e[i] = a[2 * i], o[i] = a[2 * i + 1];
	fft(e), fft(o);
	for (size_t i = 0; i < n / 2; i++) {
		const std::complex<double> t = std::polar(1.0, -2 * M_PI * i / n) * o[i];

		a[i] = e[i] + t, a[i + n / 2] = e[i] - t;
	}
}

/* impulse responses and their partitioned spectra; direction dirs is the low frequency channel */
struct Filters {
	size_t dirs, taps, parts;
	std::vector<std::vector<double>> h[2];
	Floats spectra, twiddles;

	Filters(const Head &head, size_t d) : dirs(d + 1), taps(head.taps), parts((head.taps + B - 1) / B)
	{
		spectra.resize(dirs * parts * 2 * N);
		for (size_t i = 0; i < dirs; i++)
			for (int e = 0; e < 2; e++) {
				h[e].push_back(i < d ? head.response(360.0 * i / d, e) : head.lfe());
				for (size_t p = 0; p < parts; p++) {
					std::vector<std::complex<double>> a(N);
					float *o = &spectra[((i * parts + p) * 2 + e) * N];

					for (size_t k = 0; k < B && p * B + k < taps; k++)
						a[k] = h[e][i][p * B + k] / N;
					fft(a);
					for (int k = 0; k < B; k++)
						o[k] = a[k].real(), o[B + k] = a[k].imag();
					o[B] = a[B].real();
				}
			}
		for (int i = 1; i <= 3; i++)
			for (int s = 0; s < 2; s++)
				for (int k = 0; k < N / 4; k++)
					twiddles.push_back(s ? -sin(2 * M_PI * i * k / N) : cos(2 * M_PI * i * k / N));
	}
};

/* a scene on the SPEs */
struct Renderer {
	const Scene &s;
	const uint32_t mode, channels, batch, nspe;
	const size_t parts, ring, vsize, nv;
	std::unique_ptr<Buf> sounds, fdl, filters, twiddles, voices, out;
	std::vector<uint32_t> sound_at;
	std::vector<unsigned char> vdata;
	Floats share;
	Workers<sur_job> w;
	double upload, wall = 0, busy = 0, xfer = 0, worst = 0;	/* xfer: voices to and samples from the card */

	Renderer(Card &c, Program &p, unsigned int n, const Scene &sc, const Filters *f, unsigned int t)
		: s(sc), mode(f ? SUR_BINAURAL : SUR_PANNER), channels(f ? 2 : SUR_PAN), batch(t), nspe(n),
		  parts(f ? f->parts : 0), ring(parts + SUR_TMAX), vsize(f ? sizeof(sur_voice) : sizeof(sur_pan_voice)),
		  nv(s.voices.size()), vdata(nv * vsize), share(nspe * batch * channels * B), w(p, nspe)
	{
		const double t0 = now_s();
		size_t total = 0;

		for (auto &x : s.sounds)
			sound_at.push_back(total), total += x.size() * 4;
		sounds.reset(new Buf(c, total));
		for (size_t i = 0; i < s.sounds.size(); i++)
			write_floats(*sounds, s.sounds[i].data(), s.sounds[i].size(), sound_at[i]);
		/* the SPEs read ahead in whole DMA blocks of voices */
		voices.reset(new Buf(c, vdata.size() + 8192));
		out.reset(new Buf(c, share.size() * 4));
		if (f) {
			const size_t chunk = 1 << 20, bytes = nv * ring * 4096;
			const Floats zero(chunk / 4);

			filters.reset(new Buf(c, f->spectra.size() * 4));
			write_floats(*filters, f->spectra.data(), f->spectra.size());
			twiddles.reset(new Buf(c, f->twiddles.size() * 4));
			write_floats(*twiddles, f->twiddles.data(), f->twiddles.size());
			if (bytes >> 32)
				throw std::runtime_error("delay lines too large for the card");
			fdl.reset(new Buf(c, bytes));
			for (size_t o = 0; o < bytes; o += chunk)
				fdl->write(zero.data(), std::min(chunk, bytes - o), o);
		}
		upload = now_s() - t0;
	}
	/* blocks t .. t + n, added to o[channel] */
	void render(int64_t t, unsigned int n, float *const *o)
	{
		const double t0 = now_s();
		std::vector<sur_job> jobs(nspe);

		for (size_t i = 0; i < nv; i++) {
			const auto &v = s.voices[i];
			const uint32_t blocks = s.sounds[v.sound].size() / B;
			const uint64_t ea = be((uint64_t)sounds->ea + sound_at[v.sound]);
			const uint32_t start = be((uint32_t)((v.start + t) % blocks));

			if (mode == SUR_BINAURAL) {
				sur_voice &d = ((sur_voice *)vdata.data())[i];

				d.sound = ea, d.sound_blocks = be(blocks), d.start = start;
				d.fdl = be((uint64_t)fdl->ea + i * ring * 4096);
				for (unsigned int k = 0; k <= n; k++)
					d.dir[k] = be(s.dir(i, t + k - 1));
				for (unsigned int k = 0; k <= n + 1; k++)
					d.gain[k] = be(s.gain(i, t + k - 1));
			} else {
				sur_pan_voice &d = ((sur_pan_voice *)vdata.data())[i];
				float g[SUR_PAN];

				d.sound = ea, d.sound_blocks = be(blocks), d.start = start;
				for (unsigned int k = 0; k <= n; k++) {
					s.pan(i, t + k, g);
					swap_words(d.gain[k], g, sizeof(g));
				}
			}
		}
		double t1 = now_s();

		voices->write(vdata.data(), vdata.size());
		xfer += now_s() - t1;
		for (uint32_t i = 0; i < nspe; i++) {
			const size_t v0 = nv * i / nspe, v1 = nv * (i + 1) / nspe;
			sur_job &j = jobs[i];

			j = {};
			j.voices = be((uint64_t)voices->ea + v0 * vsize), j.nvoices = be((uint32_t)(v1 - v0));
			j.filters = be((uint64_t)(filters ? filters->ea : 0));
			j.twiddles = be((uint64_t)(twiddles ? twiddles->ea : 0));
			j.out = be((uint64_t)out->ea + (uint64_t)i * batch * channels * B * 4);
			j.mode = be(mode), j.blocks = be((uint32_t)n), j.parts = be((uint32_t)parts);
			j.ring = be((uint32_t)ring), j.slot = be((uint32_t)(t % ring)), j.first = be((uint32_t)!t);
		}
		w.run(jobs, 60);
		t1 = now_s();
		read_floats(*out, share.data(), share.size());
		xfer += now_s() - t1;
		for (uint32_t i = 0; i < nspe; i++)
			for (unsigned int k = 0; k < n; k++)
				for (uint32_t c = 0; c < channels; c++) {
					const float *x = &share[((i * batch + k) * channels + c) * B];

					for (int a = 0; a < B; a++)
						o[c][k * B + a] += x[a];
				}

		const double d = now_s() - t0;

		wall += d, busy += w.busy;
		worst = fmax(worst, d / ((double)n * B / s.rate));
	}
	std::vector<Floats> all(size_t blocks)
	{
		std::vector<Floats> r(channels, Floats(blocks * B));

		for (size_t t = 0; t < blocks; t += batch) {
			float *o[SUR_PAN];

			for (uint32_t c = 0; c < channels; c++)
				o[c] = &r[c][t * B];
			render(t, std::min<size_t>(batch, blocks - t), o);
		}
		w.finish();
		return r;
	}
};

/* 2nd order Butterworth low pass, for the LFE channel of the panner */
static void low_pass(Floats &f, double hz, double rate)
{
	const double k = tan(M_PI * hz / rate), n = 1 / (1 + M_SQRT2 * k + k * k);
	const double a1 = 2 * (k * k - 1) * n, a2 = (1 - M_SQRT2 * k + k * k) * n;
	double s1 = 0, s2 = 0;

	for (auto &x : f) {
		const double y = x * k * k * n + s1;

		s1 = 2 * k * k * n * x - a1 * y + s2;
		s2 = k * k * n * x - a2 * y;
		x = y;
	}
}

/* direct convolution in double precision, block by block fades as documented in surround.h */
static std::vector<std::vector<double>> direct_binaural(const Scene &s, const Filters &f, size_t blocks)
{
	std::vector<std::vector<double>> o(2, std::vector<double>(blocks * B));

	for (size_t v = 0; v < s.voices.size(); v++) {
		std::vector<double> x(f.taps + blocks * B), y(B);

		for (size_t t = 0; t < blocks; t++)
			for (int i = 0; i < B; i++)
				x[f.taps + t * B + i] = s.input(v, t)[i] *
					(s.gain(v, t) + ((double)s.gain(v, t + 1) - s.gain(v, t)) * i / B);
		for (size_t t = 0; t < blocks; t++)
			for (int old = 0; old < 2; old++) {
				const uint32_t d = s.dir(v, t - old), n = s.dir(v, t);

				if (old && d == n)
					continue;
				for (int e = 0; e < 2; e++) {
					const double *h = f.h[e][d].data(), *in = &x[f.taps + t * B];

					std::fill(y.begin(), y.end(), 0.0);
					for (size_t k = 0; k < f.taps; k++)
						for (int i = 0; i < B; i++)
							y[i] += h[k] * in[i - (ptrdiff_t)k];
					for (int i = 0; i < B; i++) {
						const double w = s.dir(v, t - 1) == n ? 1 :
							old ? 1 - (i + 0.5) / B : (i + 0.5) / B;

						o[e][t * B + i] += w * y[i];
					}
				}
			}
	}
	return o;
}

static std::vector<std::vector<double>> direct_pan(const Scene &s, size_t blocks)
{
	std::vector<std::vector<double>> o(SUR_PAN, std::vector<double>(blocks * B));

	for (size_t v = 0; v < s.voices.size(); v++)
		for (size_t t = 0; t < blocks; t++) {
			float g[2][SUR_PAN];

			s.pan(v, t, g[0]), s.pan(v, t + 1, g[1]);
			for (int c = 0; c < SUR_PAN; c++)
				for (int i = 0; i < B; i++)
					o[c][t * B + i] += s.input(v, t)[i] *
						(g[0][c] + ((double)g[1][c] - g[0][c]) * i / B);
		}
	return o;
}

/* signal to error ratio at least 100 dB, largest error at most 2e-5 of the peak */
static bool compare(const std::string &what, const std::vector<Floats> &a, const std::vector<std::vector<double>> &b)
{
	double err = 0, sig = 0, max = 0, peak = 0;

	for (size_t c = 0; c < a.size(); c++)
		for (size_t i = 0; i < a[c].size(); i++) {
			const double d = a[c][i] - b[c][i];

			err += d * d, sig += b[c][i] * b[c][i];
			max = std::isnan(d) ? NAN : fmax(max, fabs(d)), peak = fmax(peak, fabs(b[c][i]));
		}

	const double snr = 10 * log10(sig / err);
	const bool ok = peak > 0.01 && snr >= 100 && max <= 2e-5 * peak;

	printf("%-66s error %.1f dB, largest %.2g of the peak: %s\n", what.c_str(), -snr, max / peak, ok ? "ok" : "FAILED");
	return ok;
}

static bool checks(Card &c, Program &p)
{
	static const struct { size_t voices, taps; unsigned int dirs, nspe, batch, blocks; double speed; } t[] = {
		{ 1, 64, 8, 1, 1, 20, 0 },	/* shorter than a partition */
		{ 5, 512, 72, 4, 6, 40, 30 },	/* some blocks move */
		{ 23, 700, 360, 4, 6, 40, 300 },	/* all do, by several directions */
		{ 37, 512, 72, 2, 5, 25, 90 },
		{ 3, 1537, 16, 3, 3, 40, 2000 },	/* directions come back within a job */
		{ 4, 24000, 24, 4, 6, 130, 60 },	/* half a second */
	};
	bool ok = true;

	printf("against direct convolution in double precision (limits: -100 dB, 2e-5 of the peak)\n");
	for (auto &k : t) {
		const Scene s = moving(k.voices, k.speed, k.dirs);
		const Filters f(Head(s.rate, k.taps, k.taps > 600 ? 0.02 : 0), k.dirs);
		Renderer r(c, p, k.nspe, s, &f, k.batch);
		char what[200];

		snprintf(what, sizeof(what), "%zu voices, %zu taps, %u directions, %.0f deg/s, %u SPEs, batch %u:",
			 k.voices, k.taps, k.dirs, k.speed, k.nspe, k.batch);
		ok &= compare(what, r.all(k.blocks), direct_binaural(s, f, k.blocks));
	}
	for (unsigned int nspe = 1; nspe <= 4; nspe++) {
		const Scene s = moving(nspe * 11, 90, 72);
		Renderer r(c, p, nspe, s, nullptr, nspe == 2 ? 1 : 6);

		ok &= compare("5.1 panner, " + std::to_string(nspe * 11) + " voices, " + std::to_string(nspe) + " SPEs:",
			      r.all(50), direct_pan(s, 50));
	}
	return ok;
}

/* one x86 core: voice blocks per second of real time */
static double x86_binaural(const Scene &s, const Filters &f, size_t blocks)
{
	RefConv r(s.voices.size(), f.parts, f.spectra.data(), f.twiddles.data());
	Floats l(B), q(B);
	const double t0 = now_s();

	for (size_t t = 0; t < blocks; t++) {
		r.begin();
		for (size_t v = 0; v < s.voices.size(); v += 2) {
			const size_t n = std::min<size_t>(2, s.voices.size() - v);
			const float *in[2] = { s.input(v, t), n > 1 ? s.input(v + 1, t) : nullptr };
			const float g0[2] = { s.gain(v, t), n > 1 ? s.gain(v + 1, t) : 0 };
			const float g1[2] = { s.gain(v, t + 1), n > 1 ? s.gain(v + 1, t + 1) : 0 };

			r.input(v, n, in, g0, g1);
			for (size_t k = 0; k < n; k++)
				r.convolve(v + k, s.dir(v + k, (int64_t)t - 1), s.dir(v + k, t));
		}
		r.end(l.data(), q.data());
	}
	return now_s() - t0;
}

static double x86_pan(const Scene &s, size_t blocks)
{
	std::vector<Floats> o(SUR_PAN, Floats(B));
	float *p[SUR_PAN];
	const double t0 = now_s();

	for (int c = 0; c < SUR_PAN; c++)
		p[c] = o[c].data();
	for (size_t t = 0; t < blocks; t++)
		for (size_t v = 0; v < s.voices.size(); v++) {
			float g[2][SUR_PAN];

			s.pan(v, t, g[0]), s.pan(v, t + 1, g[1]);
			ref_pan(p, SUR_PAN, s.input(v, t), g[0], g[1]);
		}
	return now_s() - t0;
}

struct Setup { const char *name; size_t taps; unsigned int dirs; double speed; size_t voices; };

/* the same scene on 1, 2, 4 SPEs and x86, then how many voices keep up with real time */
static bool bench(Card &c, Program &p, const Setup &k, unsigned int batch, double seconds)
{
	const size_t blocks = (size_t)ceil(seconds * 48000 / B / batch) * batch;
	const double len = (double)blocks * B / 48000;
	const bool pan = !k.taps;
	const Scene s = moving(k.voices, k.speed, k.dirs);
	std::unique_ptr<Filters> f;
	std::vector<Floats> one;
	double t1 = 0, speed = 0;
	bool ok = true;

	if (!pan)
		f.reset(new Filters(Head(s.rate, k.taps, k.taps > 600 ? 0.02 : 0), k.dirs));
	printf("\n%s, batches of %u blocks (%.1f ms)\n", k.name, batch, batch * B / 48.0);
	printf("voices  SPEs  upload s  audio s  render s  transfers  SPE s   x real time  scaling  longest batch / its length\n");
	for (unsigned int n = 1; n <= 4; n *= 2) {
		Renderer r(c, p, n, s, f.get(), batch);
		const std::vector<Floats> o = r.all(blocks);

		if (n == 1)
			one = o, t1 = r.wall;
		/* the shares are added in another order */
		ok &= compare("  " + std::to_string(n) + " SPEs against 1:", o,
			      { std::vector<double>(one[0].begin(), one[0].end()),
				std::vector<double>(one[1].begin(), one[1].end()),
				std::vector<double>(one[pan ? 2 : 0].begin(), one[pan ? 2 : 0].end()),
				std::vector<double>(one[pan ? 3 : 0].begin(), one[pan ? 3 : 0].end()),
				std::vector<double>(one[pan ? 4 : 0].begin(), one[pan ? 4 : 0].end()),
				std::vector<double>(one[pan ? 5 : 0].begin(), one[pan ? 5 : 0].end()) });
		printf("%6zu  %4u  %8.3f  %7.2f  %8.4f  %9.4f  %5.3f  %11.2f  %7.2f  %.3f\n", k.voices, n, r.upload, len, r.wall,
		       r.xfer, r.busy, len / r.wall, t1 / r.wall, r.worst);
		speed = len / r.wall;
	}

	const double x = pan ? x86_pan(s, blocks) : x86_binaural(s, *f, blocks);

	printf("x86, one core: %.2f x real time, about %.0f voices\n", len / x, len / x * k.voices);

	/* bisection, between voice counts which do and do not keep up; memory is a limit too */
	size_t lo = 0, hi = 0, n = std::max(1.0, k.voices * speed);
	double worst = 0;

	for (int i = 0; i < 7; i++) {
		bool fits = false;

		try {
			const Scene m = moving(n, k.speed, k.dirs);
			Renderer r(c, p, 4, m, f.get(), batch);

			r.all(blocks);
			fits = r.worst < 1;
			if (fits)
				worst = r.worst;
		} catch (const std::exception &e) {
			printf("%zu voices: %s\n", n, e.what());
		}
		(fits ? lo : hi) = n;
		n = !hi ? lo * 5 / 4 : !lo ? hi * 3 / 4 : (lo + hi) / 2;
		if (!n || (lo && hi && hi - lo < lo / 32 + 1))
			break;
	}
	printf("4 SPEs: %zu voices with every batch in real time (longest %.3f of its length)\n", lo, worst);
	return ok;
}

/* the channels of a WAV file as loudspeakers around the head */
struct Channels {
	Scene scene;
	std::unique_ptr<Filters> f;
	Wav out;
	double wall = 0, feed = 0, len = 0;
};

static Channels binaural_channels(Card &c, Program &p, const Wav &w, size_t taps, double room)
{
	static const double pos[9][8] = { {}, { 0 }, { 30, -30 }, { 30, -30, 0 }, { 30, -30, 110, -110 },
		{ 30, -30, 0, 110, -110 }, { 30, -30, 0, NAN, 110, -110 }, { 30, -30, 0, NAN, 180, 90, -90 },
		{ 30, -30, 0, NAN, 150, -150, 90, -90 } };
	const size_t n = w.ch.size(), frames = w.ch[0].size(), ring = 2 * SUR_TMAX;
	const size_t blocks = (frames + taps + B - 1) / B;
	Channels q;
	Scene &s = q.scene;
	Wav &o = q.out;

	if (n > 8 || !frames)
		throw std::runtime_error("1 to 8 channels, please");
	s.rate = o.rate = w.rate, s.dirs = 72, s.fixed = true, s.level = 0.5;
	for (size_t i = 0; i < n; i++) {
		const double az = pos[n][i];

		s.sounds.push_back(Floats(ring * B));
		s.voices.push_back({ i, 0, 0, 0, std::isnan(az) ? s.dirs : fmod(lround(az / 5) + 72, 72) });
	}

	q.f.reset(new Filters(Head(w.rate, taps, room), s.dirs));
	Renderer r(c, p, std::min<size_t>(n, 4), s, q.f.get(), SUR_TMAX);

	o.ch.assign(2, Floats((blocks + SUR_TMAX) * B));
	for (size_t t = 0; t < blocks; t += SUR_TMAX) {
		const double t0 = now_s();
		float *to[2] = { &o.ch[0][t * B], &o.ch[1][t * B] };

		for (size_t i = 0; i < n; i++) {
			Floats b(SUR_TMAX * B);

			if (t * B < frames)
				std::copy_n(&w.ch[i][t * B], std::min(b.size(), frames - t * B), b.data());
			write_floats(*r.sounds, b.data(), b.size(), r.sound_at[i] + t % ring * B * 4);
		}
		q.feed += now_s() - t0;
		r.render(t, SUR_TMAX, to);
	}
	r.w.finish();
	for (auto &x : o.ch)
		x.resize(frames + taps);
	q.wall = r.wall, q.len = (double)blocks * B / w.rate;
	return q;
}

static void play_wav(Card &c, Program &p, const char *in, const char *out, size_t taps, double room)
{
	const Wav w = wav_read(in);
	const Channels q = binaural_channels(c, p, w, taps, room);
	const size_t clipped = out ? wav_write(out, q.out) : 0;

	printf("%s: %zu channels, %.2f s at %u Hz, %zu taps: %.3f s rendering + %.3f s input, %.1f x real time, "
	       "%zu samples clipped\n", in, w.ch.size(), (double)w.ch[0].size() / w.rate, w.rate, taps, q.wall, q.feed,
	       q.len / (q.wall + q.feed), clipped);
}

/* noise in all channels of 5.1 and 7.1 against direct convolution */
static bool check_channels(Card &c, Program &p)
{
	std::mt19937 gen(8);
	std::uniform_real_distribution<float> u(-0.5, 0.5);
	bool ok = true;

	for (size_t n : { 6, 8 }) {
		Wav w;

		w.ch.assign(n, Floats(10007));
		for (auto &x : w.ch)
			for (auto &y : x)
				y = u(gen);

		const size_t taps = 3000;
		const Channels q = binaural_channels(c, p, w, taps, 0.02);
		std::vector<std::vector<double>> o(2, std::vector<double>(w.ch[0].size() + taps));

		for (size_t v = 0; v < n; v++)
			for (int e = 0; e < 2; e++)
				for (size_t k = 0; k < taps; k++)
					for (size_t i = 0; i < w.ch[v].size(); i++)
						o[e][i + k] += q.scene.level * w.ch[v][i] *
							q.f->h[e][q.scene.voices[v].phase][k];
		ok &= compare(std::to_string(n) + " channels of a file, 3000 taps:", q.out.ch, o);
	}
	return ok;
}

static int usage()
{
	fprintf(stderr, "surround [-m number] surround_spu.elf: checks (0) and measurements (1 .. 5), default all\n"
		"surround -i in.wav [-o out.wav] [-t taps] [-r room level] surround_spu.elf: channels to binaural\n"
		"surround -o out.wav [-5] [-n voices] [-t taps] [-r room level] [-d directions] [-v deg/s] [-s seconds]\n"
		"         [-b blocks per batch] [-S SPEs] surround_spu.elf: moving sources to binaural or 5.1 (-5)\n");
	return 2;
}

int main(int argc, char **argv)
{
	const char *in = nullptr, *out = nullptr;
	size_t taps = 512, voices = 12;
	unsigned int dirs = 72, batch = SUR_TMAX, nspe = 4;
	double room = 0, speed = 45, seconds = 5;
	bool five = false;
	int which = -1;
	int o;

	while ((o = getopt(argc, argv, "i:o:t:r:n:d:v:s:b:S:m:5")) != -1)
		switch (o) {
		case 'i': in = optarg; break;
		case 'o': out = optarg; break;
		case 't': taps = strtoull(optarg, nullptr, 0); break;
		case 'r': room = atof(optarg); break;
		case 'n': voices = strtoull(optarg, nullptr, 0); break;
		case 'd': dirs = strtoul(optarg, nullptr, 0); break;
		case 'v': speed = atof(optarg); break;
		case 's': seconds = atof(optarg); break;
		case 'b': batch = strtoul(optarg, nullptr, 0); break;
		case 'S': nspe = strtoul(optarg, nullptr, 0); break;
		case '5': five = true; break;
		case 'm': which = atoi(optarg); break;
		default: return usage();
		}
	if (optind != argc - 1 || !taps || !voices || !dirs || !batch || batch > SUR_TMAX || !nspe || !(seconds > 0))
		return usage();
	setvbuf(stdout, nullptr, _IOLBF, 0);
	try {
		Card c;
		Program p(c, argv[optind]);

		if (in) {
			play_wav(c, p, in, out, taps, room);
			return 0;
		}
		if (out) {
			const Scene s = moving(voices, speed, dirs);
			std::unique_ptr<Filters> f(five ? nullptr : new Filters(Head(s.rate, taps, room), dirs));
			Renderer r(c, p, nspe, s, f.get(), batch);
			Wav w;

			w.ch = r.all(ceil(seconds * s.rate / B));
			if (five)
				low_pass(w.ch[3], 120, s.rate);

			const size_t clipped = wav_write(out, w);

			printf("%zu voices, %.2f s: %.1f x real time, %zu samples clipped\n", voices,
			       (double)w.ch[0].size() / s.rate, w.ch[0].size() / r.wall / s.rate, clipped);
			return 0;
		}

		bool ok = which > 0 || (checks(c, p) & check_channels(c, p));

		static const struct { Setup s; unsigned int batch; } m[] = {
			{ { "1: binaural, 512 taps, 72 directions, 45 deg/s", 512, 72, 45, 512 }, 6 },
			{ { "2: binaural, 512 taps, 72 directions, 45 deg/s", 512, 72, 45, 512 }, 1 },
			{ { "3: binaural, 512 taps, 360 directions, 120 deg/s: nearly every block moves", 512, 360, 120, 256 }, 6 },
			{ { "4: binaural, 0.5 s room (24000 taps), 72 directions, at rest", 24000, 72, 0, 64 }, 6 },
			{ { "5: 5.1 panner, 45 deg/s", 0, 72, 45, 512 }, 6 },
		};

		for (int i = 0; i < 5; i++)
			if (which < 0 || which == i + 1)
				ok &= bench(c, p, m[i].s, m[i].batch, 1);
		printf("%s\n", ok ? "PASS" : "FAIL");
		return !ok;
	} catch (const std::exception &e) {
		printf("failed: %s\n", e.what());
		return 1;
	}
}
