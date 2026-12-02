/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Surround audio: job and voices shared by the host (surround.cpp) and
 * the SPEs (surround_spu.c).
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SURROUND_H
#define SURROUND_H

#include <stdint.h>

#define SUR_BLOCK	512		/* samples per block and filter partition */
#define SUR_FFT		(2 * SUR_BLOCK)
#define SUR_TMAX	6		/* most blocks per job */
#define SUR_PAN		6		/* 5.1: L R C LFE Ls Rs */
#define SUR_TWIDDLES	(6 * SUR_FFT / 4)	/* floats: cos, sin of -2 pi k i / 1024, i = 1, 2, 3 */

enum { SUR_BINAURAL, SUR_PANNER };

/*
 * A spectrum is 512 real and 512 imaginary parts (4096 bytes); bin 0
 * holds the real DC and (as imaginary part) the real Nyquist value.
 * Filters: [direction][partition][ear] spectra, scaled by 1 / SUR_FFT.
 * The input of block t is faded linearly from gain[t + 1] to gain[t + 2],
 * the output from direction dir[t] to dir[t + 1]. fdl: ring of the
 * voice's last input spectra.
 */
struct sur_voice {
	uint64_t sound, fdl;		/* sound: loop of sound_blocks blocks */
	uint32_t sound_blocks, start;	/* start: the loop's block for block 0 of the job */
	uint32_t dir[SUR_TMAX + 1];
	float gain[SUR_TMAX + 2];
	uint32_t pad[11];
};

/* block t is mixed into channel c with a gain from gain[t][c] to gain[t + 1][c] */
struct sur_pan_voice {
	uint64_t sound;
	uint32_t sound_blocks, start;
	float gain[SUR_TMAX + 1][SUR_PAN];
	uint32_t pad[18];
};

/* out: per block 2 (left, right) or SUR_PAN channels of SUR_BLOCK floats */
struct sur_job {
	uint64_t voices, filters, twiddles, out;
	uint32_t mode, nvoices, blocks;
	uint32_t parts;			/* filter partitions */
	uint32_t ring, slot;		/* spectra in a ring, the one of block 0 */
	uint32_t first;			/* no input before block 0 */
	uint32_t pad[16];
	uint32_t ticks;
};

#endif
