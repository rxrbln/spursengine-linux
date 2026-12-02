/* SPDX-License-Identifier: GPL-2.0 */
/*
 * All-pairs n-body: job shared by the host (nbody.cpp) and the SPEs.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef NBODY_H
#define NBODY_H

#include <stdint.h>

#define NBODY_GRAIN	32	/* particles in 4 DMA lines, n and the ranges are multiples */

/*
 * Leapfrog (kick drift kick) over steps, steps + 1 force evaluations.
 * Particles are {x, y, z, mass}, velocities {x, y, z, 0}. The positions
 * alternate between pos[0] and pos[1] and end in pos[steps & 1].
 */
struct nbody_job {
	uint64_t pos[2], vel, sync;
	uint32_t n, first, count;	/* all particles, this SPE's range */
	uint32_t steps;
	float dt, eps2;
	uint32_t self, nspe;
	uint32_t pad[15];
	uint32_t ticks;
};

#endif
