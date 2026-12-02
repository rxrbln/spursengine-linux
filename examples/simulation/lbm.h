/* SPDX-License-Identifier: GPL-2.0 */
/*
 * D2Q9 lattice Boltzmann: job shared by the host (lbm.cpp) and the SPEs.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef LBM_H
#define LBM_H

#include <stdint.h>

#define LBM_GRAIN	32	/* cells of a 128-byte line, nx is a multiple */
#define LBM_KMAX	4	/* most time steps per sweep over the grid */

/*
 * Row y of a grid: 9 planes of nx floats, f_i - w_i. Directions 0 (0,0),
 * 1 (1,0), 2 (0,1), 3 (-1,0), 4 (0,-1), 5 (1,1), 6 (-1,1), 7 (-1,-1),
 * 8 (1,-1). solid: nx words per row, 0 fluid, 0xffffffff wall. Periodic
 * in x and y. The grids alternate per sweep and end in grid[sweeps & 1].
 */
struct lbm_job {
	uint64_t grid[2], solid, sync;
	uint32_t nx, ny, y0, y1;	/* this SPE's rows */
	uint32_t steps, per_sweep;
	float omega, gx, gy;		/* velocity shift by the body force */
	uint32_t self, nspe;
	uint32_t pad[12];
	uint32_t ticks;
};

#endif
